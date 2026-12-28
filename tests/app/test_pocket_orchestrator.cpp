#include "app/pocket_orchestrator.hpp"

#include <iostream>
#include <set>
#include <sstream>
#include <stdexcept>

namespace {

using namespace pocket;
using namespace pocket::app;
constexpr std::uint64_t ms = 1'000'000;
constexpr tracking::Detection right{410, 66, 510, 186, 0.95f, 0};
constexpr tracking::Detection centered{270, 66, 370, 186, 0.95f, 0};
constexpr auto track_mode = modes::ShootMode::SubjectTrack;
constexpr auto track_ack = modes::FirmwareModeAck::SubjectTrack;

void check(bool ok, const char* reason) {
    if (!ok) throw std::runtime_error(reason);
}

OrchestratorConfig config() {
    OrchestratorConfig result{};
    result.intrinsics = {640, 360, 420, 420, 320, 180, {}, "scripted"};
    result.direction = {1, 1};
    result.servo.expected_calibration_id = "scripted";
    result.anchor.mode = composition::AnchorMode::BboxBaseline;
    result.gate.allowed = {true, true};
    result.gate.pitch.soft_limit_enabled = result.gate.yaw.soft_limit_enabled = true;
    return result;
}

bool moves(const ControlSample& sample) {
    return sample.rates.pitch || sample.rates.yaw;
}

void cycle(std::uint64_t session) {
    std::uint64_t now = 1'000 * ms;
    PocketOrchestrator app(config(), session, now);
    std::uint32_t id = 0;
    std::uint32_t shot_id = 0;
    std::uint64_t previous_ns = 0;
    std::set<std::uint32_t> recorded;
    std::set<std::uint32_t> seen;
    std::ostringstream events;
    std::vector<std::uint8_t> y(640 * 360, 128);
    ControlSample last{};
    const auto advance = [&](unsigned count) {
        for (unsigned i = 0; i < count; ++i) {
            now += 10 * ms;
            app.feedback(now, {true, {}, {}});
            last = app.tick(now, 1, [](const auto& sample) {
                check(sample.roll == 0, "nonzero roll");
                return true;
            });
        }
    };
    auto frame = [&](std::vector<tracking::Detection> detections,
                     std::optional<tracking::Point2f> select = {}, bool record = false,
                     std::uint64_t age = 0) {
        advance(3);
        ++id;
        auto preview = std::make_shared<record::Frame>(record::Frame{id, now, {}});
        // Sample a real Y plane once per cycle. Later frames exercise lifecycle state.
        const auto event = app.process({session, id, now - age, std::move(detections),
            id == 1 ? y.data() : nullptr, 640, {}, select, preview, record}, now,
            [&](const auto&, const auto& shot) {
                check(!shot_id && shot.id == id, "snapshot used a different frame");
                shot_id = shot.id;
                return true;
            });
        check(event.mono_ns >= previous_ns && event.frame_id == id && event.session_id == session,
              "frame provenance or monotonic clock");
        previous_ns = event.mono_ns;
        check(seen.insert(event.frame_id).second, "duplicate event");
        if (record) {
            check(event.recording_active && preview->id == event.frame_id, "record provenance");
            recorded.insert(preview->id);
        }
        if (event.shot_status == record::ShotStatus::saved)
            check(shot_id == event.frame_id && !event.shot_file.empty(), "shot event provenance");
        write_event(events, event);
        return event;
    };

    auto event = frame({right});
    check(event.subject_state == tracking::SubjectState::Observing &&
          std::string(event.mode) == "observing" && !event.motion_authorized && !moves(last),
          "startup did not observe");
    check(event.sharpness_label == quality::SharpnessLabel::LowTexture, "Y plane sharpness label");
    const auto mode_epoch = app.request_mode(track_mode);
    check(!app.confirm_mode(mode_epoch - 1, track_ack), "stale mode acknowledgement accepted");
    check(app.confirm_mode(mode_epoch, track_ack), "mode acknowledgement rejected");
    event = frame({right}, tracking::Point2f{460, 126});
    check(event.subject_state == tracking::SubjectState::Locked && !event.motion_authorized,
          "selection did not wait for an observation");
    frame({right});
    event = frame({right});
    check(event.motion_authorized && event.servo_status == control::ServoStatus::Active, "following not authorized");
    advance(1);
    check(moves(last) && last.frame_id == id, "following did not emit motion for the selected frame");

    for (const auto x : {530.f, 530.f, 505.f, 480.f, 455.f, 438.f}) {
        event = frame({right, {x, 66, x + 100, 186, 0.94f, 0}});
        if (event.subject_state == tracking::SubjectState::Hold) break;
    }
    check(std::string(event.reason) == "ambiguous_crossing" && !event.motion_authorized &&
          !moves(event.gate), "crossing did not cancel immediately");
    frame({right}, tracking::Point2f{420, 126});
    frame({right});
    frame({right});
    advance(1);
    check(moves(last), "reselection did not resume following");
    advance(22);
    check(!moves(last), "silent inference stall retained motion");
    event = frame({right}, {}, false, 210 * ms);
    check(std::string(event.reason) == "expired" && !moves(event.gate) && !event.motion_authorized,
          "expired observation did not hold");
    app.cancel();
    event = frame({centered});
    check(event.subject_state == tracking::SubjectState::Observing && !moves(last), "cancel did not observe");
    frame({centered}, tracking::Point2f{320, 126});
    for (unsigned i = 0; i < 22; ++i) frame({centered}, {}, i < 12);
    check(shot_id && recorded.size() == 12, "script missed snapshot or recording");
    for (const auto encoded_id : recorded)
        check(seen.count(encoded_id) == 1, "encoded ID has no decision");
    check(seen.count(shot_id) == 1, "shot ID has no decision");

    ++session;
    app.reset_session(session, now);
    check(!app.confirm_mode(mode_epoch, track_ack), "previous session confirmation survived reset");
    event = frame({centered});
    check(std::string(event.mode) == "observing" && event.subject_state == tracking::SubjectState::Observing &&
          !event.motion_authorized && !moves(last), "reset restored authorization");
    std::istringstream serialized(events.str());
    std::string line;
    std::size_t lines = 0;
    while (std::getline(serialized, line)) {
        ++lines;
        check(line.find("\"frame_id\":" + std::to_string(lines) + ",") != std::string::npos &&
              line.find("\"roll\":0") != std::string::npos, "JSONL frame or roll");
    }
    check(lines == seen.size(), "JSONL row count");
    std::cout << "cycle=" << session - 1 << " events=" << lines << " traced_record_frames="
              << recorded.size() << " traced_shots=1 startup=observing restart=observing\n";
}

}  // namespace

int main() {
    try {
        for (std::uint64_t session = 1; session <= 3; ++session) cycle(session);
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
