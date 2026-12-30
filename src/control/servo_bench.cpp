#include "control/servo_bench.hpp"

#include "calibration/calibration_loader.hpp"
#include "control/visual_servo.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <locale>
#include <stdexcept>
#include <vector>

namespace pocket::control {
namespace {

using calibration::AngularError;
using calibration::Point2d;
constexpr auto calibration_id = "nominal_imx415_fl28_640x360";
constexpr std::uint64_t ms = 1'000'000;
constexpr double radians = 0.017453292519943295;
constexpr double joint_limit_deg = 45;
constexpr std::int16_t joint_limit_cdeg = 4500;

calibration::CalibrationConfig nominal_calibration() {
    const auto result = calibration::load_calibration_yaml(POCKET_NOMINAL_CALIBRATION_PATH,
                                                           calibration_id, true, false);
    if (!result.ok) throw std::runtime_error(result.error);
    if (!result.config->nominal) throw std::runtime_error("servo benchmarks require nominal calibration");
    return *result.config;
}

class SceneCamera {
public:
    SceneCamera(const calibration::CalibrationConfig& config, Point2d reference)
        : model(config.intrinsics, config.direction), ref(reference), direction_(config.direction) {
        const auto normalized = model.undistort_pixel(ref.x, ref.y).value();
        ref_yaw_ = std::atan(normalized.x);
        ref_pitch_ = std::atan(normalized.y);
    }

    AngularError world_point(Point2d neutral_pixel) const {
        return model.compute_angular_error(neutral_pixel, ref).value();
    }

    Point2d image_point(AngularError world, AngularError joints) const {
        const double x = std::tan(ref_yaw_ + direction_.yaw_sign * (world.yaw_deg - joints.yaw_deg) * radians);
        const double y = std::tan(ref_pitch_ + direction_.pitch_sign * (world.pitch_deg - joints.pitch_deg) * radians);
        return model.project_normalized(x, y).value();
    }

    const calibration::CameraModel model;
    const Point2d ref;

private:
    calibration::AxisDirection direction_;
    double ref_yaw_{}, ref_pitch_{};
};

struct AxisPlant {
    double angle_deg{}, velocity_deg_s{};
    int limit_hits{};

    void advance(std::int16_t requested_ddeg_s, double elapsed_s) {
        constexpr double time_constant_s = 0.08;
        velocity_deg_s += elapsed_s / (time_constant_s + elapsed_s) *
                          (requested_ddeg_s * 0.1 - velocity_deg_s);
        const double next_angle = angle_deg + velocity_deg_s * elapsed_s;
        if (std::abs(next_angle) >= joint_limit_deg) {
            if (std::abs(angle_deg) < joint_limit_deg) ++limit_hits;
            velocity_deg_s = 0;
        }
        angle_deg = std::clamp(next_angle, -joint_limit_deg, joint_limit_deg);
    }
};

struct GimbalPlant {
    AxisPlant yaw, pitch;

    AngularError angles() const { return {yaw.angle_deg, pitch.angle_deg}; }
    JointAngles feedback() const {
        return {static_cast<std::int16_t>(std::lround(pitch.angle_deg * 100)),
                static_cast<std::int16_t>(std::lround(yaw.angle_deg * 100))};
    }
    void advance(AxisRates rates, double elapsed_s) {
        yaw.advance(rates.yaw, elapsed_s);
        pitch.advance(rates.pitch, elapsed_s);
    }
};

GateConfig bench_gate_config() {
    const AxisLimits limits{300, 3000, -joint_limit_cdeg, joint_limit_cdeg, true};
    return {{true, true}, limits, limits, 80 * ms};
}

ServoConfig bench_servo_config() {
    ServoConfig config{};
    config.expected_calibration_id = calibration_id;
    return config;
}

bool moving(AxisRates rates) {
    return rates.yaw != 0 || rates.pitch != 0;
}

void count_reversal(int rate, int& previous_sign, int& reversals) {
    if (rate == 0) return;
    const int sign = rate > 0 ? 1 : -1;
    if (previous_sign != 0 && previous_sign != sign) ++reversals;
    previous_sign = sign;
}

void step_response(StepBenchTrial& result, const SceneCamera& camera, int width, int height) {
    constexpr int delay_ms = 100;
    constexpr int visual_step_ms = 33;
    constexpr int cancel_ms = 3000;
    constexpr std::uint64_t start = ms;
    const double dx = result.init_x_pct * width / 100;
    const double dy = result.init_y_pct * height / 100;
    const auto target_world = camera.world_point({camera.ref.x + dx, camera.ref.y + dy});

    VisualServo servo(bench_servo_config());
    Gate gate(bench_gate_config());
    GimbalPlant plant{};
    std::array<AngularError, delay_ms + 1> history{};
    result.soft_limit_margin_deg = joint_limit_deg;
    gate.connect(start);
    gate.feedback(start, true, plant.feedback());
    if (gate.submit(gate.epoch(), {100, 100}, start, start + 150 * ms) || moving(gate.decide(start, 1)))
        ++result.unauthorized_outputs;
    const auto epoch = gate.epoch();
    if (!gate.arm(epoch, start)) throw std::runtime_error("step benchmark could not arm the simulation gate");

    AxisRates rates{};
    int in_band_since = -1;
    int pitch_sign = 0, yaw_sign = 0;
    for (int t = 0; t <= 3500; ++t) {
        const auto now = start + t * ms;
        const auto joints = plant.angles();
        history[t % history.size()] = joints;
        if (t % 10 == 0) gate.feedback(now, true, plant.feedback());
        if (t == cancel_ms) gate.cancel();
        if (t >= delay_ms && (t - delay_ms) % visual_step_ms == 0) {
            const int captured = t - delay_ms;
            const auto observed = start + captured * ms;
            const auto pixel = camera.image_point(target_world, history[captured % history.size()]);
            const auto command = servo.compute(camera.model, pixel, camera.ref, observed, now);
            gate.submit(epoch, command.rates, observed, observed + 150 * ms);
        }
        if (t == cancel_ms && gate.submit(epoch, {100, 100}, now, now + 150 * ms))
            ++result.unauthorized_outputs;
        if (t % 10 == 0) {
            rates = gate.decide(now, 1);
            if (moving(rates) && (t >= cancel_ms || gate.epoch() != epoch || !gate.valid_for_write(now, rates)))
                ++result.unauthorized_outputs;
            count_reversal(rates.pitch, pitch_sign, result.reversals);
            count_reversal(rates.yaw, yaw_sign, result.reversals);
        }

        const auto pixel = camera.image_point(target_world, joints);
        const double x = pixel.x - camera.ref.x;
        const double y = pixel.y - camera.ref.y;
        if (std::abs(x) <= 0.05 * width && std::abs(y) <= 0.05 * height) {
            if (in_band_since < 0) in_band_since = t;
            if (result.settle_time_s < 0 && t - in_band_since >= 500)
                result.settle_time_s = in_band_since / 1000.0;
        } else {
            in_band_since = -1;
        }
        const double overshoot_pct = -100 * (x * dx + y * dy) / (dx * dx + dy * dy);
        result.max_overshoot_pct = std::max(result.max_overshoot_pct, overshoot_pct);
        plant.advance(rates, 0.001);
        result.soft_limit_margin_deg = std::min(result.soft_limit_margin_deg,
            joint_limit_deg - std::max(std::abs(plant.yaw.angle_deg), std::abs(plant.pitch.angle_deg)));
    }
    const auto fb = plant.feedback();
    const bool cdeg_hit = std::abs(fb.yaw_cdeg) >= joint_limit_cdeg || std::abs(fb.pitch_cdeg) >= joint_limit_cdeg;
    result.limit_hits = plant.yaw.limit_hits + plant.pitch.limit_hits + (cdeg_hit && plant.yaw.limit_hits == 0 && plant.pitch.limit_hits == 0 ? 1 : 0);
    result.passed = result.settle_time_s >= 0 && result.settle_time_s <= 2.0 &&
                    result.limit_hits == 0 && result.unauthorized_outputs == 0;
}

double transition(double time, double begin, double end) {
    const double t = std::clamp((time - begin) / (end - begin), 0.0, 1.0);
    return t * t * (3 - 2 * t);
}

tracking::Detection person_box(Point2d eye) {
    const auto x = static_cast<float>(eye.x);
    const auto y = static_cast<float>(eye.y);
    return {x - 32, y - 18, x + 32, y + 104, 0.95f, 0};
}

composition::PoseKeypoints subject_pose(Point2d eye, bool facing_away) {
    const auto x = static_cast<float>(eye.x);
    const auto y = static_cast<float>(eye.y);
    composition::PoseKeypoints pose{};
    if (!facing_away) {
        pose.left_eye = {x - 7, y, 0.95f};
        pose.right_eye = {x + 7, y, 0.95f};
    }
    pose.left_shoulder = {x - 23, y + 28, 0.95f};
    pose.right_shoulder = {x + 23, y + 28, 0.95f};
    return pose;
}

bool scheduled(int frame, int first) {
    return frame >= first && frame <= first + 9 * 165 && (frame - first) % 165 == 0;
}

void composition_trial(CompositionBenchTrial& result, const SceneCamera& camera, int width, int height) {
    constexpr int fps = 30;
    constexpr std::uint64_t second_ns = 1'000 * ms;
    constexpr std::uint64_t session = 1;
    tracking::ByteTracker tracker;
    tracking::SubjectSelector selector;
    selector.reset_session(session);
    composition::AnchorConfig anchor_config{};
    anchor_config.mode = result.mode;
    composition::FramingAnchor anchor(anchor_config);
    VisualServo servo(bench_servo_config());
    Gate gate(bench_gate_config());
    gate.connect(ms);
    GimbalPlant plant{};
    int reselect_frame = 2, hidden_until = 0;
    bool explicitly_selected = false, restarting = false, was_wrong = false;
    std::uint64_t motion_epoch = 0;
    const auto revoke = [&] {
        gate.cancel();
        anchor.reset();
        servo.reset();
        explicitly_selected = false;
    };
    const auto distractor = person_box({560, 120});
    std::vector<tracking::Detection> detections;
    detections.reserve(2);
    result.frames = 60 * fps;
    for (int frame = 0; frame < result.frames; ++frame) {
        const auto now = ms + frame * second_ns / fps;
        const double t = static_cast<double>(frame) / fps;
        const double phase = (result.trial - 1) * 0.7;
        const auto subject = camera.world_point({camera.ref.x + 90 * transition(t, 12, 28) -
            150 * transition(t, 40, 55) + 12 * std::sin(t * 0.5 + phase),
            camera.ref.y + 32 * (1 - transition(t, 7, 11)) + 8 * std::sin(t * 0.7 + phase)});
        const auto eye = camera.image_point(subject, plant.angles());
        const bool visible = frame >= hidden_until;
        const double ref_x = 0.50 * width;
        const double ref_y = 0.35 * height;
        if (visible && std::abs(eye.x - ref_x) <= 0.10 * width &&
            std::abs(eye.y - ref_y) <= 0.10 * height) ++result.composed_frames;

        gate.feedback(now, true, plant.feedback());
        if (scheduled(frame, 90)) {
            ++result.occlusions;
            hidden_until = frame + 5;
            reselect_frame = frame + 10;
            explicitly_selected = false;
        }
        if (scheduled(frame, 170)) {
            ++result.cancellations;
            reselect_frame = frame + 10;
            selector.cancel();
            revoke();
        }

        detections.clear();
        if (frame >= hidden_until) detections.push_back(person_box(eye));
        detections.push_back(distractor);
        const auto tracks = tracker.update(detections, now);
        bool wrong = false, authorized = false, reacquired_without_selection = false;
        if (frame == reselect_frame) {
            const auto status = selector.select({static_cast<float>(eye.x), static_cast<float>(eye.y + 15)},
                                                 {width, height, width, height}, tracks, now).status;
            explicitly_selected = status == tracking::SelectStatus::Selected;
            motion_epoch = gate.epoch();
            if (explicitly_selected && !gate.arm(motion_epoch, now))
                throw std::runtime_error("composition benchmark could not arm the simulation gate");
        } else {
            const bool locked = selector.state() == tracking::SubjectState::Locked;
            if (!explicitly_selected && reselect_frame > 2 && frame >= hidden_until && frame < reselect_frame)
                ++result.revoke_probe_frames;
            const auto update = selector.update(session, selector.epoch(), now, now, tracks);
            if (update.observation) {
                reacquired_without_selection = !explicitly_selected;
                const auto& box = update.observation->box;
                const double center = (box.x1 + box.x2) * 0.5;
                wrong = frame < hidden_until || std::abs(center - 560) < std::abs(center - eye.x);
                const auto selected_eye = wrong ? Point2d{560, 120} : eye;
                const auto framing = anchor.update(subject_pose(selected_eye, t >= 37 && t < 38.2), box, now);
                if (framing.valid) {
                    if (framing.source == composition::AnchorSource::ShoulderFallback)
                        ++result.shoulder_fallback_frames;
                    const auto output = servo.compute(camera.model, {framing.anchor_px.x, framing.anchor_px.y},
                                                      camera.ref, now, now, 0, framing.gain_scale);
                    if (output.status == ServoStatus::Active || output.status == ServoStatus::InDeadzone)
                        authorized = gate.submit(motion_epoch, output.rates, now, now + 150 * ms);
                }
            }
            if (!authorized && (locked || update.observation)) {
                // Preserve a loss-induced Hold state so later detections can probe for an automatic relock.
                if (selector.state() == tracking::SubjectState::Locked) selector.cancel();
                revoke();
            }
        }

        if (wrong && !was_wrong) ++result.wrong_subject_switches;
        was_wrong = wrong;
        const auto sample = gate.decide(now, 1);
        const auto rates = gate.valid_for_write(now, sample) ? sample : AxisRates{};
        if (authorized) ++result.authorized_frames;
        const bool restart = reacquired_without_selection || (!explicitly_selected && (authorized || moving(rates)));
        if (restart && !restarting) ++result.auto_restarts_after_revoke;
        restarting = restart;
        plant.advance(rates, 1.0 / fps);
    }
    result.in_frame_composition_rate = static_cast<double>(result.composed_frames) / result.frames;
}

std::ofstream csv_output(const std::string& path) {
    std::ofstream out;
    out.imbue(std::locale::classic());
    out.exceptions(std::ios::failbit | std::ios::badbit);
    out.open(path);
    return out;
}

}  // namespace

std::array<StepBenchTrial, 20> run_p4b_step_bench(const std::string& csv_path) {
    const auto config = nominal_calibration();
    const auto& intrinsics = config.intrinsics;
    const SceneCamera camera(config, {intrinsics.width * 0.5, intrinsics.height * 0.5});
    std::array<StepBenchTrial, 20> results{};
    constexpr std::array<const char*, 4> directions{"left", "right", "up", "down"};
    for (int i = 0; i < static_cast<int>(results.size()); ++i) {
        auto& result = results[i];
        const int direction = i / 5;
        const double primary_pct = (direction % 2 == 0 ? -1 : 1) * (19.0 + 0.5 * (i % 5));
        const double secondary_pct = 0.5 * (i % 5 - 2);
        result.trial = i + 1;
        result.direction = directions[direction];
        result.init_x_pct = direction < 2 ? primary_pct : secondary_pct;
        result.init_y_pct = direction < 2 ? secondary_pct : primary_pct;
        step_response(result, camera, intrinsics.width, intrinsics.height);
    }
    if (!csv_path.empty()) {
        auto out = csv_output(csv_path);
        out << "trial,direction,init_x_pct,init_y_pct,settle_time_s,max_overshoot_pct,reversals,"
               "min_limit_margin_deg,limit_hits,unauthorized_outputs,passed\n";
        for (const auto& row : results) {
            out << row.trial << ',' << row.direction << ',' << row.init_x_pct << ',' << row.init_y_pct << ','
                << row.settle_time_s << ',' << row.max_overshoot_pct << ',' << row.reversals << ','
                << row.soft_limit_margin_deg << ',' << row.limit_hits << ',' << row.unauthorized_outputs << ','
                << row.passed << '\n';
        }
        out.close();
    }
    return results;
}

std::array<CompositionBenchTrial, 6> run_p4c_composition_ab(const std::string& csv_path) {
    const auto config = nominal_calibration();
    const auto& intrinsics = config.intrinsics;
    const auto ref = composition::preset_reference_px(composition::FramingPreset::CenterEyeLine,
                                                       intrinsics.width, intrinsics.height);
    const SceneCamera camera(config, {ref.x, ref.y});
    std::array<CompositionBenchTrial, 6> results{};
    for (int i = 0; i < static_cast<int>(results.size()); ++i) {
        auto& result = results[i];
        result.mode = i < 3 ? composition::AnchorMode::BboxBaseline :
                             composition::AnchorMode::EyeLineWithShoulderFallback;
        result.trial = 1 + i % 3;
        composition_trial(result, camera, intrinsics.width, intrinsics.height);
    }
    if (!csv_path.empty()) {
        auto out = csv_output(csv_path);
        out << "mode,trial,frames,composed_frames,authorized_frames,shoulder_fallback_frames,occlusions,"
               "cancellations,revoke_probe_frames,in_frame_composition_rate,wrong_subject_switches,auto_restarts_after_revoke\n";
        for (const auto& row : results) {
            const auto mode = row.mode == composition::AnchorMode::BboxBaseline ? "bbox_baseline" : "eye_line";
            out << mode << ',' << row.trial << ',' << row.frames << ',' << row.composed_frames << ','
                << row.authorized_frames << ',' << row.shoulder_fallback_frames << ',' << row.occlusions << ','
                << row.cancellations << ',' << row.revoke_probe_frames << ',' << row.in_frame_composition_rate
                << ',' << row.wrong_subject_switches << ',' << row.auto_restarts_after_revoke << '\n';
        }
        out.close();
    }
    return results;
}

PredictiveServoBench run_predictive_servo_bench() {
    const calibration::CameraModel model{{640, 360, 322, 322, 320, 180, {}, "predictive_bench"}, {1, -1}};
    ServoConfig config;
    config.expected_calibration_id = model.calibration_id();
    config.inner_deadzone_deg = config.outer_deadzone_deg = 0;
    config.k_ff = 0.85;
    const auto target_px = [&](double angle_deg) {
        return *model.project_normalized(std::tan(angle_deg * radians), 0);
    };
    const auto rms = [&](bool predictive) {
        auto settings = config;
        settings.enable_alpha_beta_prediction = predictive;
        VisualServo servo(settings);
        std::uint64_t stamp = 100 * ms;
        double camera = 0, camera_rate = 0, energy = 0;
        std::array<double, 2> delayed_camera{}, delayed_rate{};
        constexpr int frames = 450, warmup = 60;
        for (int i = 0; i < frames; ++i) {
            const auto step_ns = (28 + 5 * (i % 3)) * ms;
            const auto delay_ns = (i % 3 == 0 ? 71 : i % 3 == 1 ? 66 : 61) * ms;
            const auto observed = stamp - delay_ns;
            const auto slot = i % delayed_camera.size();
            const double current_target = 12 * std::sin(stamp * 1e-9);
            const double observed_target = 12 * std::sin(observed * 1e-9);
            const auto output = servo.compute(model, target_px(observed_target - delayed_camera[slot]),
                                               {320, 180}, observed, stamp, 0, 1,
                                               GimbalRate{delayed_rate[slot], 0});
            delayed_camera[slot] = camera;
            delayed_rate[slot] = camera_rate;
            if (i >= warmup) energy += (current_target - camera) * (current_target - camera);
            camera_rate = output.rates.yaw * 0.1;
            camera += camera_rate * step_ns * 1e-9;
            stamp += step_ns;
        }
        return std::sqrt(energy / (frames - warmup));
    };

    PredictiveServoBench result;
    result.baseline_rms_deg = rms(false);
    result.predictive_rms_deg = rms(true);
    config.enable_alpha_beta_prediction = true;
    VisualServo fixed(config), switched(config);
    bool active = true;
    for (int i = 0; i < 60; ++i) {
        const auto stamp = (100 + 33 * i) * ms;
        const auto target = target_px(25 + i * 0.12);
        const double reference_x = i < 20 ? 320.0 : i < 40 ? 640.0 / 3 : 1280.0 / 3;
        const auto a = fixed.compute(model, target, {320, 180}, stamp, stamp + 50 * ms, 0, 1, GimbalRate{});
        const auto b = switched.compute(model, target, {reference_x, 180}, stamp, stamp + 50 * ms,
                                        0, 1, GimbalRate{});
        active = active && a.status == ServoStatus::Active && b.status == ServoStatus::Active;
        result.preset_derivative_kick_dps = std::max(result.preset_derivative_kick_dps,
            std::abs(a.estimated_target_rate.yaw_deg_s - b.estimated_target_rate.yaw_deg_s));
    }
    result.passed = active && result.predictive_rms_deg < result.baseline_rms_deg &&
        result.preset_derivative_kick_dps == 0;
    return result;
}

}  // namespace pocket::control
