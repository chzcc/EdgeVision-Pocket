#include "common/bounded_queue.hpp"
#include "common/latest_slot.hpp"
#include "tracking/subject_selector.hpp"

#include <cstdlib>
#include <future>
#include <iostream>
#include <stdexcept>
#include <thread>

using namespace pocket::tracking;
using namespace pocket::common;

#define CHECK(expr) do { if (!(expr)) { std::cerr << __LINE__ << ": " #expr "\n"; std::abort(); } } while (false)

namespace {
const FrameTransform plain{100, 50, 100, 50};
const TrackedObject a{7, 0, .9f, 0, 0, 30, 40};
const TrackedObject b{7, 0, .9f, 40, 0, 70, 40};

void mapping() {
    FrameTransform tf{100, 50, 200, 200, 0, 50, 2};
    const auto check = [&](Point2f point) {
        const auto source = map_preview_to_source(point, tf);
        CHECK(source && source->x == 10 && source->y == 5);
    };
    check({20, 60});
    CHECK(!map_preview_to_source({20, 49}, tf));
    CHECK(!map_preview_to_source({20, 150}, tf));
    CHECK(!map_preview_to_source({200, 60}, tf));
    tf.rotate_180 = true;
    check({179, 139});
    tf.mirror_x = true;
    check({20, 139});
    tf.rotate_180 = false;
    check({179, 60});
    tf.scale = 0;
    CHECK(!map_preview_to_source({20, 60}, tf));
    tf = plain;
    check({10, 5});
}

void authorization() {
    SubjectSelector s;
    s.reset_session(1);
    CHECK(s.select({80, 2}, plain, {a}, 1).status == SelectStatus::NoTarget);
    CHECK(s.select({-1, 2}, plain, {a}, 1).status == SelectStatus::OutOfBounds);
    CHECK(s.select({1, 2}, {}, {a}, 1).status == SelectStatus::InvalidInput);
    auto other = a;
    other.track_id = 8;
    CHECK(s.select({2, 2}, plain, {a, other}, 1).status == SelectStatus::AmbiguousOverlap);
    CHECK(s.state() == SubjectState::Observing);
    const auto first = s.select({2, 2}, plain, {a}, 1);
    CHECK(first.status == SelectStatus::Selected);
    s.cancel();
    CHECK(!s.current_observation());
    CHECK(s.update(1, first.epoch, 2, 2, {a}).status == UpdateStatus::StaleEpoch);
    const auto second = s.select({42, 2}, plain, {b}, 3);
    CHECK(second.status == SelectStatus::Selected && second.epoch > first.epoch);
    const auto epoch = second.epoch;
    CHECK(s.update(1, epoch, 10, 10, {b}).status == UpdateStatus::Ok);
    CHECK(s.update(1, first.epoch, 20, 40'000'020, {a}).status == UpdateStatus::StaleEpoch);
    CHECK(s.update(2, epoch, 20, 20, {a}).status == UpdateStatus::StaleSession);
    CHECK(s.update(1, epoch, 10, 20, {a}).status == UpdateStatus::StaleTimestamp);
    CHECK(s.update(1, epoch, 9, 20, {a}).status == UpdateStatus::StaleTimestamp);
    CHECK(s.update(1, epoch, 22, 21, {a}).status == UpdateStatus::StaleTimestamp);
    for (int i = 0; i < 3; ++i) {
        const auto obs = s.current_observation();
        CHECK(obs && obs->obs_ns == 10 && obs->box.x1 == 40 && obs->epoch == epoch);
    }
    s.reset_session(2);
    CHECK(!s.current_observation() && s.state() == SubjectState::Observing);
}

void expiry() {
    ByteTrackConfig cfg;
    cfg.max_time_lost_ns = 300'000'000;
    cfg.track_buffer = 1;
    ByteTracker tracker(cfg);
    const Detection d{0, 0, 30, 40, .9f, 0};
    CHECK(tracker.update({d, {1, 2, 1, 4, .9f, 0}, {1, 2, 4, 1, .9f, 0}}, 0).size() == 1);
    CHECK(tracker.update({d}, 300'000'000).at(0).track_id == 1);
    CHECK(tracker.update({d}, 600'000'001).empty());
    CHECK(tracker.removed().at(0).track_id == 1);
    CHECK(tracker.update({d}, 600'000'002).at(0).track_id == 2);
    CHECK(tracker.update({}, 600'000'003).empty() && tracker.removed().empty());
    CHECK(tracker.update({}, 600'000'004).empty() && tracker.removed().at(0).track_id == 2);
    try {
        tracker.update({}, 0);
        CHECK(false);
    } catch (const std::invalid_argument&) {}
}

enum class Scene { Single, Stand, Turn, Cross, Occluded, Exit };

void replay(Scene scene, std::uint64_t step, bool pause) {
    ByteTracker tracker;
    SubjectSelector selector;
    selector.reset_session(1);
    Detection person{10, 10, 40, 45, .9f, 0};
    Detection passer{55, 10, 85, 45, .9f, 0};
    std::vector<Detection> input{person};
    if (scene == Scene::Cross) input.push_back(passer);
    const auto initial = tracker.update(input, 0);
    const auto selected = selector.select({20, 20}, plain, initial, 0);
    CHECK(selected.status == SelectStatus::Selected);
    const auto id = initial.at(0).track_id;
    for (int frame = 1; frame <= 4; ++frame) {
        const auto time = frame * step;
        if (scene == Scene::Stand) input.front().y1 -= 2;
        if (scene == Scene::Turn) input.front().x2 -= 2;
        if (scene == Scene::Single) {
            ++input.front().x1;
            ++input.front().x2;
        }
        if (scene == Scene::Cross) {
            input.back().x1 -= 9;
            input.back().x2 -= 9;
        }
        if (scene == Scene::Exit) {
            input.front().x1 += 10;
            input.front().x2 += 10;
        }
        if (frame == 4 && scene == Scene::Occluded) input.clear();
        if (frame == 4 && scene == Scene::Exit) input = {person};
        const auto now = time + (pause && frame == 4 ? 300'000'000 : 0);
        const auto tracks = tracker.update(input, now);
        const auto result = selector.update(1, selected.epoch, time, now, tracks);
        UpdateStatus expected = UpdateStatus::Ok;
        if (frame == 4) {
            if (scene == Scene::Cross) expected = UpdateStatus::AmbiguousCrossing;
            if (scene == Scene::Occluded || scene == Scene::Exit) expected = UpdateStatus::TargetLost;
            if (pause) expected = UpdateStatus::Expired;
        }
        CHECK(result.status == expected);
        if (expected == UpdateStatus::Ok) {
            CHECK(result.observation && result.observation->track_id == id);
            continue;
        }
        CHECK(!result.observation && !selector.current_observation());
        CHECK(selector.state() == SubjectState::Hold && selector.epoch() > selected.epoch);
        const auto recovered = tracker.update({person}, now + step);
        CHECK(selector.update(1, selected.epoch, now + step, now + step, recovered).status == UpdateStatus::StaleEpoch);
        CHECK(selector.update(1, selector.epoch(), now + step, now + step, recovered).status == UpdateStatus::NotLocked);
        CHECK(!selector.current_observation());
    }
}

void queues() {
    BoundedQueue<int> fifo(2);
    CHECK(fifo.push(1) && fifo.push(2) && fifo.push(3) && fifo.dropped_count() == 1);
    fifo.stop();
    int value = 0;
    CHECK(fifo.pop(value) && value == 2 && fifo.pop(value) && value == 3 && !fifo.pop(value));

    LatestSlot<int> slot;
    std::thread producer([&] {
        for (int i = 1; i <= 100; ++i) CHECK(slot.publish(i));
    });
    producer.join();
    CHECK(slot.published_count() == 100 && slot.superseded_count() == 99);
    CHECK(slot.try_take() == 100 && !slot.try_take());
    auto reader = std::async(std::launch::async, [&] { return slot.take(value); });
    CHECK(slot.publish(101) && reader.get() && value == 101);
    auto waiter = std::async(std::launch::async, [&] { return slot.take(value); });
    slot.stop();
    CHECK(!waiter.get() && !slot.publish(102));

    LatestSlot<std::shared_ptr<int>> leases;
    int released = 0;
    const auto lease = [&] {
        return std::shared_ptr<int>(new int, [&](int* ptr) {
            CHECK(leases.published_count() == 2);
            ++released;
            delete ptr;
        });
    };
    CHECK(leases.publish(lease()) && leases.publish(lease()) && released == 1);
    leases.stop();
    CHECK(released == 2 && !leases.try_take());
}
}  // namespace

int main() {
    mapping();
    authorization();
    expiry();
    queues();
    for (auto scene : {Scene::Single, Scene::Stand, Scene::Turn, Scene::Cross, Scene::Occluded, Scene::Exit}) {
        replay(scene, 33'333'333, false);
        replay(scene, 66'666'666, false);
        replay(scene, 33'333'333, true);
    }
    std::cout << "18/18 replays passed, false authorizations=0, revivals=0\n";
}
