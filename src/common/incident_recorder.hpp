#pragma once

#include "system/power_governor.hpp"

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <vector>

namespace pocket {

enum class IncidentEvent { Frame, Coasting, Hold, RecordFault, Stop, Fault };
enum class IncidentReason { Stop, Fault, RecordFault };

struct IncidentEntry {
    std::uint64_t timestamp_ns = 0;
    std::uint32_t frame_id = 0;
    std::uint64_t subject_epoch = 0;
    std::uint64_t motion_epoch = 0;
    double servo_yaw_dps = 0;
    double servo_pitch_dps = 0;
    system::PowerTier power_tier = system::PowerTier::Standby;
    system::ThermalState thermal_state = system::ThermalState::Normal;
    std::size_t record_queue_depth = 0;
    IncidentEvent event_tag = IncidentEvent::Frame;
};

// Single owner. Append from the observation path and dump from shutdown/fault handling.
class IncidentRecorder {
public:
    explicit IncidentRecorder(std::size_t capacity = 300);
    void push(const IncidentEntry& entry);
    bool dump_json(const std::filesystem::path& path, IncidentReason reason) const;
    std::size_t size() const { return size_; }

private:
    std::vector<IncidentEntry> entries_;
    std::size_t next_ = 0;
    std::size_t size_ = 0;
};

}  // namespace pocket
