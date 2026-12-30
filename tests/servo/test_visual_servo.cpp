#include "control/visual_servo.hpp"
#include "tracking/subject_selector.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <deque>
#include <iostream>
#include <limits>

using namespace pocket::calibration;
using namespace pocket::control;
using namespace pocket::tracking;

#define CHECK(expr) do { if (!(expr)) { std::cerr << __LINE__ << ": " #expr "\n"; std::abort(); } } while (false)

namespace {
constexpr std::uint64_t ms = 1'000'000;
const double rad = std::acos(-1.0) / 180;
constexpr Point2d center{960, 540};
// Synthetic FL2.8 wide-angle fixture, in pixels at 1920 x 1080.
const CameraIntrinsics lens{1920, 1080, 1050, 1040, center.x, center.y,
                            {-0.18, 0.045, 0.001, -0.002, -0.006}, "FL2.8-sim"};
const CameraModel camera(lens, {1, -1});

ServoConfig config(ServoMode mode = ServoMode::ProportionalDeadzone) {
    ServoConfig cfg;
    cfg.mode = mode;
    cfg.expected_calibration_id = lens.calibration_id;
    return cfg;
}

Point2d project(const CameraModel& model, double x, double y) {
    const auto px = model.project_normalized(x, y);
    CHECK(px);
    return *px;
}

void round_trip() {
    double worst = 0;
    for (bool rotate : {false, true}) {
        for (bool mirror : {false, true}) {
            auto c = lens;
            c.rotate_180 = rotate;
            c.mirror_x = mirror;
            const CameraModel model(c, {1, -1});
            double squared = 0;
            int count = 0;
            for (int row = -6; row <= 6; ++row) {
                for (int col = -10; col <= 10; ++col) {
                    const double x = col * 0.1;
                    const double y = row * 0.1;
                    const auto px = project(model, x, y);
                    const auto ray = model.undistort_pixel(px.x, px.y);
                    CHECK(ray);
                    const auto back = project(model, ray->x, ray->y);
                    squared += std::pow(back.x - px.x, 2) + std::pow(back.y - px.y, 2);
                    ++count;
                }
            }
            const double rms = std::sqrt(squared / count);
            CHECK(rms < 1e-4);
            worst = std::max(worst, rms);
            const auto origin = project(model, 0, 0);
            CHECK(origin.x == (rotate != mirror ? 1919 - center.x : center.x));
            CHECK(origin.y == (rotate ? 1079 - center.y : center.y));
        }
    }
    std::cout << "FL2.8 worst RMS px=" << worst << '\n';
}

void directions() {
    int count = 0;
    for (int repeat = 0; repeat < 3; ++repeat) {
        VisualServo servo(config());
        for (const auto point : {Point2d{0, 0}, {-1, 0}, {1, 0}, {0, -1}, {0, 1}}) {
            const auto out = servo.compute(camera, project(camera, point.x*0.3, point.y*0.3),
                                           center, count, count);
            CHECK(out.status == (count % 5 == 0 ? ServoStatus::InDeadzone : ServoStatus::Active));
            CHECK((out.rates.yaw > 0) - (out.rates.yaw < 0) == point.x);
            CHECK((out.rates.pitch > 0) - (out.rates.pitch < 0) == -point.y);
            ++count;
        }
    }
    const auto tilted = camera.compute_angular_error(project(camera, 1, 0),
                                                     project(camera, 0.25, 0), 30*rad);
    const double angle = 45 - std::atan(0.25)/rad;
    CHECK(tilted && std::abs(tilted->yaw_deg - angle*std::sqrt(0.75)) < 1e-7);
    CHECK(std::abs(tilted->pitch_deg - angle*0.5) < 1e-7);
    std::cout << "directions=" << count << "/15 roll30 yaw=" << tilted->yaw_deg
              << " pitch=" << tilted->pitch_deg << '\n';
}

void check_hold(ServoOutput out, ServoStatus expected) {
    CHECK(out.status == expected && out.rates.yaw == 0 && out.rates.pitch == 0);
}

void safety() {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    const auto right = project(camera, 0.5, 0);
    VisualServo servo(config(ServoMode::FeedforwardLatencyComp));
    const auto reject = [&](const CameraModel& model, ServoStatus status) {
        CHECK(servo.compute(camera, right, center, 1, 1).rates.yaw == 300);
        check_hold(servo.compute(model, right, center, 2, 2), status);
        CHECK(servo.compute(camera, project(camera, 0.02, 0), center, 3, 3).status ==
              ServoStatus::InDeadzone);
        servo.reset();
    };
    reject(CameraModel{}, ServoStatus::HoldUncalibrated);
    reject(CameraModel(lens, {0, -1}), ServoStatus::HoldUncalibrated);
    reject(CameraModel(lens, {1, 2}), ServoStatus::HoldUncalibrated);
    auto bad = lens;
    bad.dist[4] = nan;
    reject(CameraModel(bad, {1, -1}), ServoStatus::HoldUncalibrated);
    bad = lens;
    bad.calibration_id = "other";
    reject(CameraModel(bad, {1, -1}), ServoStatus::HoldCalibMismatch);
    check_hold(VisualServo().compute(camera, right, center, 1, 1), ServoStatus::HoldCalibMismatch);
    CHECK(servo.compute(camera, right, center, 0, 150*ms).status == ServoStatus::Active);
    check_hold(servo.compute(camera, right, center, 0, 150*ms+1), ServoStatus::HoldStale);
    check_hold(servo.compute(camera, right, center, 2, 1), ServoStatus::HoldStale);
    check_hold(servo.compute(camera, {nan, 0}, center, 1, 1), ServoStatus::HoldInvalidInput);
    check_hold(servo.compute(camera, right, {0, inf}, 1, 1), ServoStatus::HoldInvalidInput);
    check_hold(servo.compute(camera, right, center, 1, 1, nan), ServoStatus::HoldInvalidInput);
    for (float gain : {-1.f, static_cast<float>(nan), static_cast<float>(inf)})
        check_hold(servo.compute(camera, right, center, 1, 1, 0, gain), ServoStatus::HoldInvalidInput);
    bad = lens;
    bad.dist = {-1, 0, 0, 0, 0};
    check_hold(servo.compute(CameraModel(bad, {1, -1}), {2010, 540}, center, 1, 1),
               ServoStatus::HoldInvalidInput);
    CHECK(!camera.project_normalized(inf, 0));
    CHECK(!camera.undistort_pixel(1e100, 0));
    CHECK(servo.compute(camera, right, center, 1, 1, 0, 1e30f).rates.yaw == 300);
    servo.reset();
    CHECK(servo.compute(camera, project(camera, -0.5, 0), center, 1, 1).rates.yaw == -300);
}

void hysteresis_and_prediction() {
    VisualServo baseline(config());
    const auto sample = [&](double angle) {
        return baseline.compute(camera, project(camera, std::tan(angle*rad), 0), center, 0, 0);
    };
    check_hold(sample(1.2), ServoStatus::InDeadzone);
    CHECK(sample(2.0).rates.yaw == 44);
    CHECK(sample(1.2).rates.yaw == 26);
    check_hold(sample(0.7), ServoStatus::InDeadzone);
    check_hold(sample(1.2), ServoStatus::InDeadzone);

    VisualServo ff(config(ServoMode::FeedforwardLatencyComp));
    const auto first = project(camera, std::tan(3*rad), 0);
    const auto second = project(camera, std::tan(4*rad), 0);
    CHECK(ff.compute(camera, first, center, 0, 0).rates.yaw == 66);
    // 1 degree in 20 ms, filtered to 10 deg/s plus 1.32 deg/s of camera motion.
    CHECK(ff.compute(camera, second, center, 20*ms, 120*ms).rates.yaw == 185);
    ff.reset();
    CHECK(ff.compute(camera, second, center, 20*ms, 120*ms).rates.yaw == 88);
}

void smooth_deadzone_convergence() {
    auto cfg = config();
    cfg.inner_deadzone_deg = 2.2;
    cfg.outer_deadzone_deg = 4.2;
    cfg.kp_yaw = 1.6;
    cfg.kp_pitch = 1.5;
    const auto sample = [](VisualServo& servo, double angle, std::uint64_t t = 0) {
        return servo.compute(camera, project(camera, std::tan(angle * rad), 0), center, t, t);
    };

    VisualServo baseline(cfg);
    check_hold(sample(baseline, 4.19), ServoStatus::InDeadzone);
    CHECK(sample(baseline, 4.21).rates.yaw == 67);

    cfg.smooth_deadzone = true;
    VisualServo servo(cfg);
    check_hold(sample(servo, 4.19), ServoStatus::InDeadzone);
    for (const double angle : {4.21, 4.25, 4.19, 3.0, 2.24, 2.21}) {
        const auto output = sample(servo, angle);
        CHECK(std::abs(output.yaw_err_deg - angle) < 1e-6);
        CHECK(output.status == ServoStatus::Active);
        CHECK(output.rates.yaw == std::lround((angle - cfg.inner_deadzone_deg) * cfg.kp_yaw * 10));
    }
    check_hold(sample(servo, 2.19), ServoStatus::InDeadzone);
    check_hold(sample(servo, 4.19), ServoStatus::InDeadzone);

    const auto at_inner = project(camera, std::tan(2.2 * rad), 0);
    const auto at_outer = project(camera, std::tan(4.2 * rad), 0);
    cfg.inner_deadzone_deg = std::abs(camera.compute_angular_error(at_inner, center, 0)->yaw_deg);
    cfg.outer_deadzone_deg = std::abs(camera.compute_angular_error(at_outer, center, 0)->yaw_deg);
    VisualServo boundary(cfg);
    CHECK(boundary.compute(camera, at_outer, center, 0, 0).rates.yaw == 32);
    check_hold(boundary.compute(camera, at_inner, center, 0, 0), ServoStatus::InDeadzone);

    VisualServo noisy_smooth(cfg);
    baseline.reset();
    int prev_plain = 0, prev_smooth = 0, plain_reversals = 0, smooth_reversals = 0;
    for (int i = 0; i < 20; ++i) {
        const auto point = project(camera, std::tan((i % 2 ? -0.055 : 0.055) * rad),
                                   std::tan((i % 2 ? 4.19 : 4.21) * rad));
        const auto plain = baseline.compute(camera, point, center, i, i);
        const auto smooth = noisy_smooth.compute(camera, point, center, i, i);
        CHECK(smooth.status == ServoStatus::Active && smooth.rates.pitch < 0);
        plain_reversals += prev_plain * plain.rates.yaw < 0;
        smooth_reversals += prev_smooth * smooth.rates.yaw < 0;
        prev_plain = plain.rates.yaw;
        prev_smooth = smooth.rates.yaw;
    }
    CHECK(plain_reversals == 19 && smooth_reversals == 0);

    servo.reset();
    double angle = 8.0;
    double speed = 0.0;
    bool settled = false;
    for (std::uint64_t step = 0; step < 200; ++step) {
        const auto out = sample(servo, angle, step * 50 * ms);
        CHECK(out.rates.yaw >= 0 && out.rates.pitch == 0);
        if (out.rates.yaw == 0) settled = true;
        if (settled) CHECK(out.rates.yaw == 0);
        // A first-order actuator with a 450 ms time constant retains some speed as the command tapers.
        speed += (out.rates.yaw / 10.0 - speed) * (0.05 / 0.45);
        const double next = angle - speed * 0.05;
        CHECK(next > 0 && next <= angle);
        angle = next;
    }
    CHECK(settled && angle < cfg.inner_deadzone_deg + 0.05 && speed < 1e-6);
}

GateConfig gate_config() {
    GateConfig cfg;
    cfg.allowed = {true, true};
    cfg.pitch = cfg.yaw = {300, 1200, -6000, 6000, true};
    return cfg;
}

struct Frame {
    std::uint64_t captured_ns;
    Point2d pixel;
};

double simulate(Gate& gate, Point2d initial, AngularError target_speed, ServoMode mode, bool step) {
    VisualServo servo(config(mode));
    gate.connect(0);
    gate.feedback(0, true, JointAngles{});
    const auto epoch = gate.epoch();
    CHECK(gate.arm(epoch, 0));
    const auto ray = camera.undistort_pixel(initial.x, initial.y);
    CHECK(ray);
    const double initial_yaw = std::atan(ray->x)/rad;
    const double initial_pitch = -std::atan(ray->y)/rad;
    double yaw = 0;
    double pitch = 0;
    std::deque<Frame> frames;
    std::uint64_t frame_index = 0;
    int inside_ticks = 0;
    double squared_error = 0;
    const int ticks = step ? 250 : 800;
    AxisRates rates{};
    for (int tick = 0; tick <= ticks; ++tick) {
        const auto now = tick * 10 * ms;
        const auto image = [&](std::uint64_t time) {
            const double seconds = time * 1e-9;
            const double elapsed = tick == 0 ? 0 : (time - (now - 10*ms)) * 1e-10;
            const double h = initial_yaw + target_speed.yaw_deg*seconds - yaw - rates.yaw*elapsed;
            const double v = initial_pitch + target_speed.pitch_deg*seconds - pitch - rates.pitch*elapsed;
            return project(camera, std::tan(h*rad), -std::tan(v*rad));
        };
        const auto capture = frame_index * 1'000'000'000 / 30;
        if (capture <= now) {
            frames.push_back({capture, image(capture)});
            ++frame_index;
        }
        const auto current = image(now);
        yaw += rates.yaw * 0.001;
        pitch += rates.pitch * 0.001;
        const double dx = (current.x - center.x)/lens.width;
        const double dy = (current.y - center.y)/lens.height;
        CHECK(std::hypot(dx, dy) < 0.3);
        if (step) {
            inside_ticks = std::abs(dx) <= 0.05 && std::abs(dy) <= 0.05 ? inside_ticks + 1 : 0;
            if (inside_ticks == 51) {
                CHECK(tick - 50 <= 200);
                return (tick - 50)*0.01;
            }
        } else if (tick > 400) {
            squared_error += dx*dx + dy*dy;
        }

        gate.feedback(now, true, JointAngles{static_cast<std::int16_t>(std::lround(pitch*100)),
                                            static_cast<std::int16_t>(std::lround(yaw*100))});
        if (!frames.empty() && now >= frames.front().captured_ns + 60*ms) {
            const auto frame = frames.front();
            frames.pop_front();
            const auto out = servo.compute(camera, frame.pixel, center, frame.captured_ns, now);
            CHECK(out.status == ServoStatus::Active || out.status == ServoStatus::InDeadzone);
            CHECK(gate.submit(epoch, out.rates, frame.captured_ns, frame.captured_ns + 150*ms));
        }
        rates = gate.decide(now, 1);
        CHECK(gate.epoch() == epoch && !gate.faulted());
    }
    CHECK(!step);
    return std::sqrt(squared_error / 400);
}

void closed_loop() {
    Gate gate(gate_config());
    double slowest = 0;
    int passed = 0;
    for (const auto direction : {Point2d{-1, 0}, {1, 0}, {0, -1}, {0, 1}}) {
        for (int i = -2; i <= 2; ++i) {
            const double offset = 0.20 + i*0.005;
            const Point2d initial{center.x + direction.x*offset*lens.width,
                                  center.y + direction.y*offset*lens.height};
            slowest = std::max(slowest, simulate(gate, initial, {}, ServoMode::ProportionalDeadzone, true));
            ++passed;
        }
    }
    std::cout << "steps=" << passed << "/20 slowest_entry_s=" << slowest << '\n';
    const AngularError speed{5, 4};
    const auto p = simulate(gate, center, speed, ServoMode::ProportionalDeadzone, false);
    const auto ff = simulate(gate, center, speed, ServoMode::FeedforwardLatencyComp, false);
    std::cout << "steady RMS frame fraction P=" << p << " FF=" << ff << std::endl;
    CHECK(ff < p);
}

Detection person(float x) {
    return {x - 100, 390, x + 100, 690, 0.95f, 0};
}

struct Chain {
    ByteTracker tracker;
    SubjectSelector selector;
    VisualServo servo{config()};
    Gate gate{gate_config()};
    std::uint64_t now{};
    std::uint64_t gate_epoch{};
    std::uint64_t track_id{};

    Chain() {
        selector.reset_session(1);
        gate.connect(now);
        gate.feedback(now, true, JointAngles{});
        select(0);
        now = 10*ms;
        CHECK(update(selector.epoch(), 10*ms, {person(1300)}) == UpdateStatus::Ok);
        CHECK(tick().yaw > 0);
    }

    void select(std::uint64_t time) {
        const auto tracks = tracker.update({person(1300)}, time);
        CHECK(tracks.size() == 1);
        CHECK(!track_id || track_id == tracks.front().track_id);
        track_id = tracks.front().track_id;
        CHECK(selector.select({1300, 540}, {1920, 1080, 1920, 1080}, tracks, time).status ==
              SelectStatus::Selected);
        gate_epoch = gate.epoch();
        CHECK(gate.arm(gate_epoch, time));
    }

    UpdateStatus update(std::uint64_t epoch, std::uint64_t captured,
                        const std::vector<Detection>& detections) {
        const auto tracks = tracker.update(detections, captured);
        const auto result = selector.update(1, epoch, captured, now, tracks);
        if (!result.observation) {
            if (selector.state() == SubjectState::Hold) {
                gate.cancel();
                servo.reset();
            }
            return result.status;
        }
        const auto& obs = *result.observation;
        CHECK(obs.track_id == track_id && obs.epoch == selector.epoch());
        const auto& box = obs.box;
        const auto out = servo.compute(camera, {(box.x1 + box.x2)/2, (box.y1 + box.y2)/2},
                                       center, obs.obs_ns, now);
        CHECK(out.status == ServoStatus::Active);
        CHECK(gate.submit(gate_epoch, out.rates, obs.obs_ns, obs.obs_ns + 150*ms));
        return result.status;
    }

    AxisRates tick(JointAngles joints = {}) {
        gate.feedback(now, true, joints);
        const auto rates = gate.decide(now, 1);
        now += 10*ms;
        return rates;
    }
};

void safety_chain() {
    int forbidden = 0;
    const auto stopped = [&](Chain& chain, JointAngles joints = {}) {
        const auto rates = chain.tick(joints);
        forbidden += rates.yaw != 0 || rates.pitch != 0;
        CHECK(chain.gate.epoch() != chain.gate_epoch && !chain.gate.faulted());
    };
    {
        Chain chain;
        const auto epoch = chain.selector.epoch();
        for (int i = 0; i < 30; ++i) {
            if (chain.now < 160*ms) CHECK(chain.tick().yaw > 0);
            else stopped(chain);
        }
        CHECK(chain.update(epoch, 20*ms, {person(1300)}) == UpdateStatus::Expired);
        stopped(chain);
    }
    {
        Chain chain;
        const auto epoch = chain.selector.epoch();
        CHECK(chain.update(epoch, 20*ms, {person(1300), person(1450)}) == UpdateStatus::Ok);
        CHECK(chain.tick().yaw > 0);
        CHECK(chain.update(epoch, 30*ms, {person(1320), person(1380)}) ==
              UpdateStatus::AmbiguousCrossing);
        stopped(chain);
        CHECK(chain.update(epoch, 40*ms, {person(1380), person(1320)}) == UpdateStatus::StaleEpoch);
        stopped(chain);
    }
    {
        Chain chain;
        const auto old_epoch = chain.selector.epoch();
        const auto old_gate = chain.gate_epoch;
        const auto delayed = chain.tracker.update({person(1300)}, 15*ms);
        CHECK(delayed.size() == 1 && delayed.front().track_id == chain.track_id);
        chain.selector.cancel();
        chain.gate.cancel();
        chain.servo.reset();
        stopped(chain);
        chain.select(chain.now);
        const auto late = chain.selector.update(1, old_epoch, 15*ms, chain.now, delayed);
        CHECK(late.status == UpdateStatus::StaleEpoch && !late.observation);
        CHECK(!chain.gate.submit(old_gate, {0, 100}, chain.now, chain.now + 150*ms));
        const auto rates = chain.tick();
        forbidden += rates.yaw != 0 || rates.pitch != 0;
        CHECK(chain.update(chain.selector.epoch(), chain.now, {person(1300)}) == UpdateStatus::Ok);
        CHECK(chain.tick().yaw > 0);
    }
    {
        Chain chain;
        stopped(chain, {0, 6001});
        stopped(chain);
        CHECK(!chain.gate.submit(chain.gate_epoch, {0, 100}, chain.now, chain.now + 150*ms));
    }
    std::cout << "forbidden_nonzero=" << forbidden << '\n';
    CHECK(forbidden == 0);
}

}  // namespace

int main() {
    round_trip();
    directions();
    safety();
    hysteresis_and_prediction();
    smooth_deadzone_convergence();
    closed_loop();
    safety_chain();
}
