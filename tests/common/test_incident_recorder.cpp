#include "common/incident_recorder.hpp"

#include <chrono>
#include <fstream>
#include <iterator>
#include <limits>
#include <string>

int main() {
    using namespace pocket;
    namespace fs = std::filesystem;
    const auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
    const auto dir = fs::temp_directory_path() / ("pocket-incident-test-" + std::to_string(stamp));
    if (!fs::create_directory(dir)) return 1;
    const auto path = dir / "incident.json";
    IncidentRecorder ring(2);
    IncidentEntry entry;
    entry.timestamp_ns = 100;
    ring.push(entry);
    entry.timestamp_ns = 200;
    entry.frame_id = 2;
    entry.subject_epoch = 3;
    entry.motion_epoch = 4;
    entry.servo_yaw_dps = std::numeric_limits<double>::infinity();
    entry.servo_pitch_dps = -2.5;
    entry.power_tier = system::PowerTier::Follow;
    entry.thermal_state = system::ThermalState::Warm;
    entry.record_queue_depth = 5;
    ring.push(entry);
    entry.timestamp_ns = 300;
    entry.event_tag = IncidentEvent::Fault;
    ring.push(entry);
    std::ofstream(path) << "old";
    const bool dumped = ring.dump_json(path, IncidentReason::Fault);
    std::ifstream file(path);
    const std::string contents{std::istreambuf_iterator<char>(file), {}};
    file.close();
    const auto blocked = dir / "blocked";
    fs::create_directory(blocked);
    const bool failed_atomically = !ring.dump_json(blocked, IncidentReason::Stop) && fs::is_directory(blocked) &&
        std::distance(fs::directory_iterator(dir), fs::directory_iterator{}) == 2;
    fs::remove(blocked);
    fs::remove(path);
    fs::remove(dir);
    const std::string fields = R"(,"frame_id":2,"subject_epoch":3,"motion_epoch":4,"servo_yaw_dps":0,"servo_pitch_dps":-2.5,"power_tier":"follow","thermal_state":"warm","record_queue_depth":5,"event_tag":)";
    const auto expected = R"({"schema_version":1,"reason":"fault","entries":[{"timestamp_ns":200)" + fields +
        R"("frame"},{"timestamp_ns":300)" + fields + "\"fault\"}]}\n";
    return dumped && failed_atomically && ring.size() == 2 && contents == expected ? 0 : 2;
}
