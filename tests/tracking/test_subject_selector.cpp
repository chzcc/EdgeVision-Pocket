#include "tracking/subject_selector.hpp"

#include <cstdlib>
#include <iostream>

using namespace pocket::tracking;

#define CHECK(expr) do { if (!(expr)) { std::cerr << __LINE__ << ": " #expr "\n"; std::abort(); } } while (false)

int main() {
    constexpr std::uint64_t ms = 1'000'000;
    constexpr FrameTransform transform{640, 360, 640, 360};
    constexpr TrackedObject target{1, 0, 0.9f, 100, 100, 200, 200, 1, 1};
    constexpr TrackedObject crossing{2, 0, 0.9f, 110, 100, 210, 200, 1, 1};
    const std::vector<TrackedObject> clear{target}, overlap{target, crossing};
    const auto select = [&](SubjectSelector& selector) {
        selector.reset_session(1);
        const auto selected = selector.select({150, 150}, transform, clear, 0);
        CHECK(selected.status == SelectStatus::Selected);
        return selected.epoch;
    };

    SubjectSelector baseline;
    const auto baseline_epoch = select(baseline);
    CHECK(baseline.update(1, baseline_epoch, ms, ms, overlap).status == UpdateStatus::AmbiguousCrossing);
    CHECK(baseline.state() == SubjectState::Hold);

    SelectorConfig config;
    config.crossing_grace_ns = 500 * ms;
    config.loss_grace_ns = 4'000 * ms;
    config.enable_reacquire_ramp = true;
    SubjectSelector selector(config);
    auto epoch = select(selector);
    const auto update = [&](std::uint64_t t, const std::vector<TrackedObject>& tracks) {
        return selector.update(1, epoch, t * ms, t * ms, tracks);
    };
    const auto coast = [&](std::uint64_t t, const std::vector<TrackedObject>& tracks) {
        const auto result = update(t, tracks);
        CHECK(result.status == UpdateStatus::Coasting && !result.observation && !selector.current_observation());
        CHECK(selector.epoch() == epoch && selector.locked_track_id() == target.track_id);
    };
    CHECK(update(1, clear).observation);
    CHECK(selector.reacquire_ramp_scale(ms) == 1.0f);
    coast(10, overlap);
    coast(310, overlap);
    CHECK(!selector.rebind_track(1, epoch, target.track_id, 310 * ms, 310 * ms, overlap));
    CHECK(!selector.rebind_track(1, epoch, crossing.track_id, 310 * ms, 310 * ms, overlap));
    coast(311, clear);
    CHECK(selector.awaiting_reidentification());
    CHECK(selector.rebind_track(1, epoch, target.track_id, 311 * ms, 311 * ms, clear));
    CHECK(!selector.awaiting_reidentification());
    CHECK(selector.reacquire_ramp_scale(311 * ms) == 0.0f);
    constexpr float previous_rate = 0, unscaled_rate = 10;
    const auto initial_rate = unscaled_rate * selector.reacquire_ramp_scale(344 * ms);
    CHECK(initial_rate - previous_rate <= 0.70f * (unscaled_rate - previous_rate));
    CHECK(selector.reacquire_ramp_scale(461 * ms) == 0.5f);
    CHECK(selector.reacquire_ramp_scale(611 * ms) == 1.0f);
    const auto resumed = update(312, clear);
    CHECK(resumed.status == UpdateStatus::Ok && resumed.observation);
    CHECK(resumed.observation->epoch == epoch && resumed.observation->track_id == target.track_id);

    coast(400, overlap);
    CHECK(selector.reacquire_ramp_scale(400 * ms) == 0.0f);
    coast(900, overlap);
    CHECK(!selector.rebind_track(1, epoch, target.track_id, 1'000 * ms, 1'000 * ms, clear));
    CHECK(update(1'000, clear).status == UpdateStatus::AmbiguousCrossing);
    CHECK(selector.state() == SubjectState::Hold && selector.epoch() != epoch);

    epoch = select(selector);
    coast(10, {});
    coast(3'800, overlap);
    coast(3'900, {});
    coast(4'000, overlap);
    coast(4'010, {});
    CHECK(update(4'011, clear).status == UpdateStatus::TargetLost);
    CHECK(selector.state() == SubjectState::Hold && selector.epoch() != epoch);
}
