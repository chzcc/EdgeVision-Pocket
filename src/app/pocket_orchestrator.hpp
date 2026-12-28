#pragma once

#include "composition/framing_anchor.hpp"
#include "control/visual_servo.hpp"
#include "modes/shoot_mode.hpp"
#include "quality/sharpness.hpp"
#include "record/record_policy.hpp"

#include <functional>
#include <iosfwd>
#include <memory>
#include <mutex>

namespace pocket::app {

struct OrchestratorConfig {
    calibration::CameraIntrinsics intrinsics;
    calibration::AxisDirection direction;
    composition::AnchorConfig anchor;
    tracking::SelectorConfig selector;
    control::ServoConfig servo;
    control::GateConfig gate;
};

struct FrameInput {
    std::uint64_t session_id{};
    std::uint32_t frame_id{};
    std::uint64_t observed_ns{};
    std::vector<tracking::Detection> detections;
    const std::uint8_t* y{};
    int stride{};
    composition::PoseKeypoints pose{};
    std::optional<tracking::Point2f> select;
    record::FramePtr preview;
    bool recording_active{};
};

struct DeviceFeedback {
    bool healthy{};
    control::JointAngles joints;
    control::AxisRates rates;
};

struct ControlSample {
    control::AxisRates rates;
    std::int16_t roll{};
    std::optional<std::uint32_t> frame_id;
};

struct OrchestratorEvent {
    std::uint64_t session_id{}, mono_ns{}, epoch{}, subject_id{};
    std::uint32_t frame_id{};
    const char* mode{"observing"};
    tracking::SubjectState subject_state{tracking::SubjectState::Observing};
    composition::AnchorSource anchor_source{composition::AnchorSource::Invalid};
    quality::SharpnessLabel sharpness_label{quality::SharpnessLabel::InvalidRoi};
    control::ServoStatus servo_status{control::ServoStatus::HoldInvalidInput};
    ControlSample gate;
    bool motion_authorized{}, recording_active{};
    record::ShotStatus shot_status{record::ShotStatus::unauthorized};
    std::string shot_file;
    const char* reason{"observing"};
};

void write_event(std::ostream& output, const OrchestratorEvent& event);

class PocketOrchestrator {
public:
    using Transmit = std::function<bool(const ControlSample&)>;
    using WriteShot = std::function<bool(const std::string&, const record::Frame&)>;

    PocketOrchestrator(OrchestratorConfig config, std::uint64_t session_id, std::uint64_t now_ns);

    // Serialize these operations on the vision thread. Media callbacks run outside the Gate lock.
    void reset_session(std::uint64_t session_id, std::uint64_t now_ns);
    std::uint64_t request_mode(modes::ShootMode mode);
    bool confirm_mode(std::uint64_t epoch, modes::FirmwareModeAck ack);
    void cancel();
    // Revokes active motion and updates VisualServo max rate (capped by Gate).
    // SpeedLimits::max_accel_ddeg_s2 is returned as the profile metadata; Gate keeps its configured accel ceiling.
    modes::SpeedLimits set_speed_profile(modes::SpeedProfile profile);
    OrchestratorEvent process(const FrameInput& frame, std::uint64_t now_ns, const WriteShot& write_shot = {});

    // Concurrent control owner. Transmit must make one nonblocking write.
    void feedback(std::uint64_t now_ns, const DeviceFeedback& feedback);
    ControlSample tick(std::uint64_t now_ns, std::uint64_t expirations, const Transmit& transmit);
    void stop_control();

private:
    void revoke_gate_locked();
    void update_gate_epoch_locked();

    const OrchestratorConfig config_;
    modes::ModeManager modes_;
    std::optional<modes::ShootMode> mode_;
    modes::ShootMode requested_{modes::ShootMode::Lock};
    std::unique_ptr<tracking::ByteTracker> tracker_;
    tracking::SubjectSelector selector_;
    composition::FramingAnchor anchor_;
    calibration::CameraModel camera_;
    control::VisualServo servo_;
    record::SnapshotController snapshot_;
    record::HighResRing previews_{1};
    std::uint64_t session_id_{}, last_frame_ns_{}, last_event_ns_{}, shot_epoch_{};

    std::mutex gate_mutex_;
    control::Gate gate_;
    std::optional<std::uint64_t> armed_epoch_;
    std::optional<std::uint32_t> intent_frame_;
    std::uint64_t gate_ns_{}, armed_ns_{}, first_intent_deadline_{}, selection_ns_{};
    bool pending_selection_{};
    DeviceFeedback feedback_{};
    ControlSample sent_{};
    bool stopped_{};
};

}  // namespace pocket::app
