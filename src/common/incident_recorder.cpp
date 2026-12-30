#include "common/incident_recorder.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <fstream>
#include <locale>
#include <stdexcept>
#include <string>
#include <system_error>
#include <utility>

namespace pocket {
namespace {

const char* name(IncidentEvent value) {
    switch (value) {
        case IncidentEvent::Frame: return "frame";
        case IncidentEvent::Coasting: return "coasting";
        case IncidentEvent::Hold: return "hold";
        case IncidentEvent::RecordFault: return "record_fault";
        case IncidentEvent::Stop: return "stop";
        case IncidentEvent::Fault: return "fault";
    }
    return "unknown";
}

const char* name(IncidentReason value) {
    switch (value) {
        case IncidentReason::Stop: return "stop";
        case IncidentReason::Fault: return "fault";
        case IncidentReason::RecordFault: return "record_fault";
    }
    return "unknown";
}

double finite(double value) { return std::isfinite(value) ? value : 0.0; }

struct PendingDump {
    std::filesystem::path dir;
    std::filesystem::path file;

    ~PendingDump() {
        std::error_code error;
        if (!file.empty()) std::filesystem::remove(file, error);
        std::filesystem::remove(dir, error);
    }
};

}  // namespace

IncidentRecorder::IncidentRecorder(std::size_t capacity) : entries_(capacity) {
    if (capacity == 0) throw std::invalid_argument("incident capacity must be positive");
}

void IncidentRecorder::push(const IncidentEntry& entry) {
    entries_[next_] = entry;
    next_ = (next_ + 1) % entries_.size();
    size_ = std::min(size_ + 1, entries_.size());
}

bool IncidentRecorder::dump_json(const std::filesystem::path& path, IncidentReason reason) const {
    static std::atomic<unsigned> sequence{0};
    const auto tick = std::chrono::steady_clock::now().time_since_epoch().count();
    auto dir = path;
    dir += ".tmp-" + std::to_string(tick) + '-' + std::to_string(sequence.fetch_add(1));
    std::error_code error;
    if (!std::filesystem::create_directory(dir, error)) return false;
    PendingDump pending{std::move(dir), {}};
    pending.file = pending.dir / "snapshot.json";
    std::ofstream out(pending.file, std::ios::binary);
    if (!out) return false;
    out.imbue(std::locale::classic());
    out << "{\"schema_version\":1,\"reason\":\"" << name(reason) << "\",\"entries\":[";
    auto index = size_ == entries_.size() ? next_ : 0;
    for (std::size_t i = 0; i < size_; ++i) {
        const auto& entry = entries_[index];
        if (i) out << ',';
        out << "{\"timestamp_ns\":" << entry.timestamp_ns << ",\"frame_id\":" << entry.frame_id
            << ",\"subject_epoch\":" << entry.subject_epoch << ",\"motion_epoch\":" << entry.motion_epoch
            << ",\"servo_yaw_dps\":" << finite(entry.servo_yaw_dps)
            << ",\"servo_pitch_dps\":" << finite(entry.servo_pitch_dps)
            << ",\"power_tier\":\"" << system::power_tier_name(entry.power_tier)
            << "\",\"thermal_state\":\"" << system::thermal_state_name(entry.thermal_state)
            << "\",\"record_queue_depth\":" << entry.record_queue_depth
            << ",\"event_tag\":\"" << name(entry.event_tag) << "\"}";
        index = (index + 1) % entries_.size();
    }
    out << "]}\n";
    out.close();
    if (!out) return false;
    std::filesystem::rename(pending.file, path, error);
    return !error;
}

}  // namespace pocket
