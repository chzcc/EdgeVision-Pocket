#include "app/pocket_orchestrator.hpp"

#include <algorithm>
#include <limits>
#include <ostream>
#include <stdexcept>
#include <utility>

namespace pocket::app {
namespace {

using modes::ShootMode;
using tracking::SubjectState;
using tracking::UpdateStatus;
using control::ServoStatus;

const char* name(SubjectState state) {
    switch (state) {
        case SubjectState::Observing: return "observing";
        case SubjectState::Locked: return "locked";
        case SubjectState::Hold: return "hold";
    }
    return "unknown";
}

const char* name(std::optional<ShootMode> mode) {
    if (!mode) return "observing";
    switch (*mode) {
        case ShootMode::Lock: return "lock";
        case ShootMode::PanFollow: return "pan_follow";
        case ShootMode::SubjectTrack: return "subject_track";
    }
    return "unknown";
}

const char* name(composition::AnchorSource value) {
    using composition::AnchorSource;
    switch (value) {
        case AnchorSource::EyeMidpoint: return "eye_midpoint";
        case AnchorSource::FacePartial: return "face_partial";
        case AnchorSource::ShoulderFallback: return "shoulder_fallback";
        case AnchorSource::HeadSafeBbox: return "head_safe_bbox";
        case AnchorSource::BboxBaseline: return "bbox_baseline";
        case AnchorSource::Expired: return "expired";
        case AnchorSource::Invalid: return "invalid";
    }
    return "unknown";
}

const char* name(quality::SharpnessLabel value) {
    using quality::SharpnessLabel;
    switch (value) {
        case SharpnessLabel::Sharp: return "sharp";
        case SharpnessLabel::BlurSuspect: return "blur_suspect";
        case SharpnessLabel::LowTexture: return "low_texture";
        case SharpnessLabel::InvalidRoi: return "invalid_roi";
    }
    return "unknown";
}

const char* name(ServoStatus value) {
    switch (value) {
        case ServoStatus::Active: return "active";
        case ServoStatus::InDeadzone: return "in_deadzone";
        case ServoStatus::HoldUncalibrated: return "hold_uncalibrated";
        case ServoStatus::HoldCalibMismatch: return "hold_calib_mismatch";
        case ServoStatus::HoldStale: return "hold_stale";
        case ServoStatus::HoldInvalidInput: return "hold_invalid_input";
    }
    return "unknown";
}

const char* name(UpdateStatus status) {
    switch (status) {
        case UpdateStatus::Ok: return "ok";
        case UpdateStatus::NotLocked: return "not_locked";
        case UpdateStatus::StaleSession: return "stale_session";
        case UpdateStatus::StaleEpoch: return "stale_epoch";
        case UpdateStatus::StaleTimestamp: return "stale_timestamp";
        case UpdateStatus::Expired: return "expired";
        case UpdateStatus::AmbiguousCrossing: return "ambiguous_crossing";
        case UpdateStatus::TargetLost: return "target_lost";
        case UpdateStatus::Coasting: return "coasting";
    }
    return "unknown";
}

quality::Rect roi(const tracking::Detection& box, int width, int height) {
    const auto x1 = static_cast<int>(std::clamp<double>(box.x1, 0, width));
    const auto y1 = static_cast<int>(std::clamp<double>(box.y1, 0, height));
    const auto x2 = static_cast<int>(std::clamp<double>(box.x2, 0, width));
    const auto y2 = static_cast<int>(std::clamp<double>(box.y2, 0, height));
    return {x1, y1, x2 - x1, y2 - y1};
}

}  // namespace

void write_event(std::ostream& out, const OrchestratorEvent& event) {
    out << "{\"session_id\":" << event.session_id << ",\"frame_id\":" << event.frame_id
        << ",\"mono_ns\":" << event.mono_ns << ",\"epoch\":" << event.epoch
        << ",\"mode\":\"" << event.mode << "\",\"subject_state\":\"" << name(event.subject_state)
        << "\",\"subject_id\":" << event.subject_id << ",\"anchor_source\":\"" << name(event.anchor_source)
        << "\",\"sharpness_label\":\"" << name(event.sharpness_label)
        << "\",\"servo_status\":\"" << name(event.servo_status)
        << "\",\"gate_rates\":{\"pitch\":" << event.gate.rates.pitch << ",\"yaw\":" << event.gate.rates.yaw
        << ",\"roll\":" << event.gate.roll << "},\"gate_frame_id\":";
    if (event.gate.frame_id) out << *event.gate.frame_id;
    else out << "null";
    out << ",\"motion_authorized\":" << (event.motion_authorized ? "true" : "false")
        << ",\"recording_active\":" << (event.recording_active ? "true" : "false")
        << ",\"shot_status\":\"" << record::shot_status_name(event.shot_status)
        << "\",\"shot_file\":\"" << event.shot_file << "\",\"reason\":\"" << event.reason << "\"}\n";
}

PocketOrchestrator::PocketOrchestrator(OrchestratorConfig config, std::uint64_t session_id,
                                       std::uint64_t now_ns)
    : config_(std::move(config)), selector_(config_.selector), anchor_(config_.anchor),
      camera_(config_.intrinsics, config_.direction), servo_(config_.servo), gate_(config_.gate) {
    reset_session(session_id, now_ns);
}

void PocketOrchestrator::reset_session(std::uint64_t session_id, std::uint64_t now_ns) {
    {
        const std::lock_guard<std::mutex> lock(gate_mutex_);
        gate_ns_ = std::max(now_ns, gate_ns_);
        gate_.connect(gate_ns_);
        armed_epoch_.reset();
        intent_frame_.reset();
        feedback_ = {};
        sent_ = {};
    }
    selector_.reset_session(session_id);
    mode_.reset();
    modes_.request_mode(ShootMode::Lock);  // Invalidate any confirmation still in flight.
    tracker_ = std::make_unique<tracking::ByteTracker>();
    anchor_.reset();
    servo_.reset();
    snapshot_.revoke();
    previews_.push({});
    session_id_ = session_id;
    last_frame_ns_ = 0;
}

std::uint64_t PocketOrchestrator::request_mode(ShootMode mode) {
    cancel();
    mode_.reset();
    requested_ = mode;
    return modes_.request_mode(mode);
}

bool PocketOrchestrator::confirm_mode(std::uint64_t epoch, modes::FirmwareModeAck ack) {
    if (!modes_.confirm_firmware_mode(epoch, ack)) return false;
    mode_ = requested_;
    return true;
}

void PocketOrchestrator::cancel() {
    {
        const std::lock_guard<std::mutex> lock(gate_mutex_);
        revoke_gate_locked();
    }
    selector_.cancel();
    snapshot_.revoke();
    anchor_.reset();
    servo_.reset();
}

modes::SpeedLimits PocketOrchestrator::set_speed_profile(modes::SpeedProfile profile) {
    cancel();
    const auto& gate = config_.gate;
    // VisualServo has one rate ceiling. Use the stricter ceiling when both axes are enabled.
    auto gate_cap = std::min(gate.pitch.max_rate_ddeg_s, gate.yaw.max_rate_ddeg_s);
    if (gate.allowed.pitch != gate.allowed.yaw)
        gate_cap = gate.allowed.pitch ? gate.pitch.max_rate_ddeg_s : gate.yaw.max_rate_ddeg_s;
    if (gate_cap <= 0) throw std::invalid_argument("speed profile requires a positive gate rate");

    auto limits = modes_.set_speed_profile(profile);
    limits.max_rate_ddeg_s = std::min(limits.max_rate_ddeg_s, gate_cap);
    // cancel() released the Gate mutex. The vision owner serializes servo operations.
    servo_.set_max_rate(limits.max_rate_ddeg_s);
    return limits;
}

void PocketOrchestrator::revoke_gate_locked() {
    gate_.cancel();
    armed_epoch_.reset();
    intent_frame_.reset();
    pending_selection_ = false;
    sent_ = {};
}

void PocketOrchestrator::update_gate_epoch_locked() {
    if (armed_epoch_ && *armed_epoch_ != gate_.epoch()) revoke_gate_locked();
}

void PocketOrchestrator::feedback(std::uint64_t now_ns, const DeviceFeedback& feedback) {
    const std::lock_guard<std::mutex> lock(gate_mutex_);
    if (stopped_) return;
    // A vision decision may have executed between receipt and lock acquisition.
    gate_ns_ = std::max(gate_ns_, now_ns);
    gate_.feedback(gate_ns_, feedback.healthy, feedback.joints);
    feedback_ = feedback;
    update_gate_epoch_locked();
}

ControlSample PocketOrchestrator::tick(std::uint64_t now_ns, std::uint64_t expirations,
                                      const Transmit& transmit) {
    const std::lock_guard<std::mutex> lock(gate_mutex_);
    gate_ns_ = std::max(gate_ns_, now_ns);
    if (stopped_ || expirations > 1 ||
        (armed_epoch_ && !intent_frame_ && gate_ns_ >= first_intent_deadline_)) revoke_gate_locked();
    const auto rates = gate_.decide(gate_ns_, expirations);
    update_gate_epoch_locked();
    ControlSample sample{};
    if (armed_epoch_ && gate_.valid_for_write(gate_ns_, rates)) sample = {rates, 0, intent_frame_};
    if (!transmit(sample)) {
        gate_.fault();
        update_gate_epoch_locked();
        return {};
    }
    sent_ = sample;
    return sample;
}

OrchestratorEvent PocketOrchestrator::process(const FrameInput& frame, std::uint64_t now_ns,
                                             const WriteShot& write_shot) {
    OrchestratorEvent event{};
    event.session_id = frame.session_id;
    event.frame_id = frame.frame_id;
    event.mono_ns = last_event_ns_ = std::max(last_event_ns_, now_ns);
    event.mode = name(mode_);
    event.recording_active = frame.recording_active;
    const auto width = config_.intrinsics.width;
    const auto height = config_.intrinsics.height;
    std::optional<tracking::Observation> observation;
    control::ServoOutput command{};
    bool selected_this_frame = false;
    const bool fresh_order = frame.session_id == session_id_ && frame.observed_ns > last_frame_ns_ &&
        frame.observed_ns <= now_ns;
    if (fresh_order) {
        last_frame_ns_ = frame.observed_ns;
        const auto tracks = tracker_->update(frame.detections, frame.observed_ns);
        const bool fresh = now_ns - frame.observed_ns < config_.selector.max_observation_age_ns;
        if (frame.select && fresh && modes_.allow_visual_outer_loop()) {
            cancel();
            selected_this_frame = selector_.select(*frame.select, {width, height, width, height}, tracks,
                frame.observed_ns).status == tracking::SelectStatus::Selected;
            event.reason = selected_this_frame ? "selected" : "selection_rejected";
        } else if (selector_.state() == SubjectState::Locked) {
            const auto update = selector_.update(session_id_, selector_.epoch(), frame.observed_ns, now_ns,
                                                 tracks);
            observation = update.observation;
            event.reason = fresh ? name(update.status) : "expired";
            if (!fresh) observation.reset();
        }
    } else {
        event.reason = frame.session_id == session_id_ ? "stale_timestamp" : "stale_session";
    }
    if (observation) {
        event.subject_id = observation->track_id;
        const auto anchor = anchor_.update(frame.pose, observation->box, frame.observed_ns);
        event.anchor_source = anchor.source;
        if (anchor.valid) {
            const auto ref = composition::preset_reference_px(composition::FramingPreset::CenterEyeLine,
                                                              width, height);
            command = servo_.compute(camera_, {anchor.anchor_px.x, anchor.anchor_px.y}, {ref.x, ref.y},
                                     frame.observed_ns, now_ns, 0, anchor.gain_scale);
            event.reason = name(command.status);
        } else {
            event.reason = "invalid_anchor";
        }
    }
    event.servo_status = command.status;

    control::AxisRates measured{};
    {
        const std::lock_guard<std::mutex> lock(gate_mutex_);
        gate_ns_ = std::max(now_ns, gate_ns_);
        gate_.decide(gate_ns_, 0);
        update_gate_epoch_locked();
        const auto age_limit = std::min(config_.selector.max_observation_age_ns, config_.servo.max_age_ns);
        const auto expires = frame.observed_ns + std::min(age_limit,
            std::numeric_limits<std::uint64_t>::max() - frame.observed_ns);
        const bool valid = observation && modes_.allow_visual_outer_loop() && gate_ns_ < expires &&
            (command.status == ServoStatus::Active || command.status == ServoStatus::InDeadzone);
        if (!valid) {
            revoke_gate_locked();
            if (selected_this_frame && !stopped_) {
                pending_selection_ = true;
                selection_ns_ = frame.observed_ns;
            }
        } else if (std::exchange(pending_selection_, false) && !stopped_ && gate_ns_ - selection_ns_ < age_limit &&
                   gate_.arm(gate_.epoch(), gate_ns_)) {
            armed_epoch_ = gate_.epoch();
            armed_ns_ = gate_ns_;
            first_intent_deadline_ = expires;
        } else if (armed_epoch_ && frame.observed_ns >= armed_ns_ &&
                   gate_.submit(*armed_epoch_, command.rates, frame.observed_ns, expires)) {
            intent_frame_ = frame.frame_id;
        } else if (!armed_epoch_ || intent_frame_ || gate_ns_ >= first_intent_deadline_) {
            event.reason = "gate_unarmed_or_rejected";
            revoke_gate_locked();
        }
        measured = feedback_.rates;
        event.gate = sent_;
        event.motion_authorized = armed_epoch_.has_value();
    }
    event.epoch = selector_.epoch();
    event.subject_state = selector_.state();
    if (width > 0 && height > 0) {
        const auto area = observation ? roi(observation->box, width, height) : quality::Rect{0, 0, width, height};
        event.sharpness_label = quality::SharpnessEvaluator::evaluate_y_plane(
            frame.y, width, height, frame.stride, area).label;
    }
    if (!event.motion_authorized) {
        snapshot_.revoke();
        servo_.reset();
        anchor_.reset();
    } else if (observation) {
        if (shot_epoch_ != event.epoch && write_shot && snapshot_.authorize(event.epoch, event.subject_id))
            shot_epoch_ = event.epoch;
        previews_.push(frame.preview && frame.preview->id == frame.frame_id ? frame.preview : record::FramePtr{});
        const auto shot = snapshot_.observe({event.epoch, event.subject_id, frame.frame_id,
            frame.observed_ns, command.status == ServoStatus::InDeadzone, measured.pitch / 10.0,
            measured.yaw / 10.0}, now_ns, previews_);
        event.shot_status = shot.status;
        if (shot.frame && write_shot) {
            const auto file = "shot-" + std::to_string(session_id_) + "-" + std::to_string(frame.frame_id) + ".ppm";
            event.shot_status = shot.complete_write(write_shot(file, *shot.frame));
            if (event.shot_status == record::ShotStatus::saved) event.shot_file = file;
        }
    }
    return event;
}

void PocketOrchestrator::stop_control() {
    const std::lock_guard<std::mutex> lock(gate_mutex_);
    stopped_ = true;
    revoke_gate_locked();
}

}  // namespace pocket::app
