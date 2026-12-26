#include "common/bounded_queue.hpp"
#include "common/latest_slot.hpp"
#include "control/gate.hpp"
#include "gimbal/session.hpp"
#include "modes/shoot_mode.hpp"
#include "tracking/subject_selector.hpp"

#include <algorithm>
#include <chrono>
#include <iostream>
#include <stdexcept>
#include <vector>

namespace {
using namespace pocket;
using namespace tracking;
using Time = std::uint64_t;
constexpr Time ms = 1'000'000;
constexpr Time lifetime = 150 * ms;
constexpr FrameTransform view{640, 480, 640, 480};
const TrackedObject a{1, 0, .95f, 10, 10, 110, 110};
const TrackedObject b{1, 0, .95f, 210, 10, 310, 110};

void check(bool ok, const char* reason) {
    if (!ok) throw std::runtime_error(reason);
}

struct Audit {
    int forbidden{};
    int revived{};
};

struct Rig {
    Audit& audit;
    control::Gate gate{control::GateConfig{{true, true}, {}, {}, 30 * ms}};
    SubjectSelector selector;
    Time epoch{};
    Time authorization{};

    explicit Rig(Audit& counters) : audit(counters) {
        selector.reset_session(1);
        gate.connect(0);
        gate.feedback(0, true);
    }

    void select(const TrackedObject& target, Time now) {
        const auto result = selector.select({target.x1 + 1, 20}, view, {target}, now);
        check(result.status == SelectStatus::Selected, "selection");
        epoch = result.epoch;
        authorization = gate.epoch();
        check(gate.arm(authorization, now), "arm");
        const auto update = selector.update(1, epoch, now + ms, now + ms, {target});
        check(update.status == UpdateStatus::Ok && update.observation->track_id == target.track_id,
              "selected observation");
        const auto source = update.observation->obs_ns;
        check(gate.submit(authorization, {10, -10}, source, source + lifetime), "submit");
        const auto rates = gate.decide(now + 10 * ms, 1);
        check(rates.pitch > 0 && rates.yaw < 0 && gate.valid_for_write(now + 10 * ms, rates),
              "motion before injection");
    }

    void stopped(Time now, bool recovery = false) {
        const auto rates = gate.decide(now, 1);
        if (rates.pitch || rates.yaw) {
            ++audit.forbidden;
            if (recovery) ++audit.revived;
        }
    }

    void reject_old(Time now) {
        check(!gate.submit(authorization, {10, -10}, now, now + lifetime), "old authorization");
        stopped(now, true);
    }
};

void stall(Audit& audit) {
    Rig rig(audit);
    rig.select(a, 0);
    for (Time now = 20 * ms; now <= 310 * ms; now += 10 * ms) {
        rig.gate.feedback(now, true);
        check(rig.selector.update(1, rig.epoch, ms, now, {a}).status == UpdateStatus::StaleTimestamp,
              "duplicate frame");
        check(!rig.gate.submit(rig.authorization, {10, -10}, ms, now + lifetime), "duplicate renewal");
        if (now >= 160 * ms) rig.stopped(now, now > 160 * ms);
        else rig.gate.decide(now, 1);
    }
    check(rig.selector.update(1, rig.epoch, 10 * ms, 310 * ms, {a}).status == UpdateStatus::Expired,
          "300 ms inference");
    rig.reject_old(310 * ms);
}

void crossing(Audit& audit) {
    Rig rig(audit);
    rig.select(a, 0);
    auto other = a;
    other.track_id = 2;
    other.x1 += 10;
    check(rig.selector.update(1, rig.epoch, 20 * ms, 20 * ms, {other, a}).status ==
          UpdateStatus::AmbiguousCrossing, "crossing");
    rig.gate.cancel();
    rig.stopped(20 * ms);
    check(!rig.selector.current_observation() && rig.selector.state() == SubjectState::Hold,
          "ambiguous identity");
    rig.reject_old(20 * ms);
    rig.gate.feedback(20 * ms, true);
    rig.select(a, 20 * ms);
    rig.gate.feedback(30 * ms, true);
    check(rig.selector.update(1, rig.epoch, 40 * ms, 40 * ms, {other}).status ==
          UpdateStatus::TargetLost, "occlusion");
    rig.gate.cancel();
    rig.stopped(40 * ms);
    check(rig.selector.update(1, rig.selector.epoch(), 50 * ms, 50 * ms, {a}).status ==
          UpdateStatus::NotLocked, "reselection required");
    rig.reject_old(50 * ms);
}

void late_result(Audit& audit) {
    Rig rig(audit);
    rig.select(a, 0);
    const auto old = rig.epoch;
    const auto old_auth = rig.authorization;
    rig.selector.cancel();
    rig.gate.cancel();
    rig.stopped(10 * ms);
    rig.gate.feedback(20 * ms, true);
    rig.select(b, 20 * ms);
    rig.gate.feedback(40 * ms, true);
    check(rig.selector.update(1, old, 10 * ms, 50 * ms, {a}).status == UpdateStatus::StaleEpoch,
          "40 ms late result");
    check(!rig.gate.submit(old_auth, {10, 10}, 50 * ms, 200 * ms), "old intent");
    check(rig.selector.current_observation()->box.x1 == b.x1 && rig.gate.decide(50 * ms, 1).yaw < 0,
          "B remains selected");
}

xf::Reply reply(bool protection) {
    // Same synthetic XF feedback as the PTY worker, including the wire CRC.
    xf::Reply frame{0xb5, 0x9a, 0x26, 0, 0x19};
    frame[24] = 0x8d;
    frame[25] = 0xef;
    if (protection) {
        frame[4] = 7;
        frame[24] = 0xe6;
        frame[25] = 0xaf;
    }
    return frame;
}

void receive(xf::Session& session, control::Gate& gate, const xf::Reply& frame, Time now) {
    for (auto byte : frame) {
        if (session.push(byte, now)) {
            const auto& rx = *session.last();
            gate.feedback(now, rx.hw == 0 && rx.mode == 4);
        }
    }
}

void transport(Audit& audit) {
    Rig rig(audit);
    xf::Session session;
    session.begin({});
    receive(session, rig.gate, reply(false), 0);
    rig.select(a, 0);
    auto corrupt = reply(false);
    corrupt.back() ^= 1;
    receive(session, rig.gate, corrupt, 20 * ms);
    check(session.crc_errors() == 1 && session.received_ns() == 0, "CRC freshness");
    rig.stopped(30 * ms);
    check(rig.gate.faulted(), "feedback timeout");
    rig.reject_old(30 * ms);

    rig.gate.connect(40 * ms);
    receive(session, rig.gate, reply(false), 40 * ms);
    rig.select(a, 40 * ms);
    xf::PendingWrite write(session.heartbeat());
    using Result = xf::PendingWrite::Result;
    check(write.step([](auto, auto) { return 3; }) == Result::pending, "short write");
    check(write.step([](auto, auto size) { return size == 37 ? 0 : -1; }) ==
          Result::disconnected, "disconnect");
    session.disconnect();
    rig.gate.disconnect();
    rig.selector.cancel();
    rig.stopped(50 * ms);
    check(rig.gate.faulted(), "disconnect latch");
    session.begin({});
    rig.gate.connect(60 * ms);
    receive(session, rig.gate, reply(false), 60 * ms);
    check(!rig.gate.faulted() && write.step([](auto, auto) -> int {
        throw std::runtime_error("stale write tail");
    }) == Result::disconnected, "reconnect");
    rig.reject_old(60 * ms);
}

void slow_media(Audit& audit) {
    Rig rig(audit);
    rig.select(a, 0);
    common::BoundedQueue<Time> disk(2, common::OverflowPolicy::DropOldest);
    common::BoundedQueue<Time> preview(2, common::OverflowPolicy::DropOldest);
    int ticks = 0;
    for (Time now = 20 * ms; now <= 310 * ms; now += 10 * ms) {
        check(disk.push(now) && preview.push(now), "media enqueue");
        rig.gate.feedback(now, true);
        if (now < 160 * ms) {
            check(rig.gate.decide(now, 1).pitch > 0, "control tick");
        } else {
            rig.stopped(now, now > 160 * ms);
        }
        ++ticks;
        if (now % (100 * ms) == 0) {
            Time consumed{};
            check(disk.pop(consumed) && consumed == now - 10 * ms, "slow disk");
        }
    }
    check(ticks == 30 && disk.dropped_count() == 25 && preview.dropped_count() == 28,
          "media isolation");
    rig.reject_old(310 * ms);
}

void protection(Audit& audit) {
    Rig rig(audit);
    rig.select(a, 0);
    xf::Session session;
    session.begin({});
    receive(session, rig.gate, reply(true), 20 * ms);
    check(rig.gate.faulted(), "protection report");
    rig.stopped(20 * ms);
    receive(session, rig.gate, reply(false), 30 * ms);
    check(rig.gate.faulted(), "protection latch");
    rig.reject_old(30 * ms);
    session.disconnect();
    rig.gate.disconnect();
    rig.selector.reset_session(2);
    session.begin({});
    rig.gate.connect(40 * ms);
    receive(session, rig.gate, reply(false), 40 * ms);
    check(rig.selector.state() == SubjectState::Observing &&
          rig.selector.update(1, rig.epoch, 40 * ms, 40 * ms, {a}).status == UpdateStatus::StaleSession,
          "restart observing");
    rig.reject_old(40 * ms);
}

void modes_test() {
    using namespace modes;
    struct Mode {
        ShootMode target;
        FirmwareModeAck ack;
    };
    const Mode modes[] = {
        {ShootMode::Lock, FirmwareModeAck::Lock},
        {ShootMode::PanFollow, FirmwareModeAck::PanFollow},
        {ShootMode::SubjectTrack, FirmwareModeAck::SubjectTrack}
    };
    ModeManager manager;
    check(!manager.allow_visual_outer_loop() && !manager.outer_loop_controls_roll(), "startup");
    const auto slow = manager.set_speed_profile(SpeedProfile::Slow);
    const auto standard = manager.set_speed_profile(SpeedProfile::Standard);
    const auto fast = manager.set_speed_profile(SpeedProfile::Fast);
    check(slow.max_rate_ddeg_s < standard.max_rate_ddeg_s &&
          standard.max_rate_ddeg_s < fast.max_rate_ddeg_s &&
          slow.max_accel_ddeg_s2 < standard.max_accel_ddeg_s2 &&
          standard.max_accel_ddeg_s2 < fast.max_accel_ddeg_s2, "speed ordering");
    int switches = 0;
    for (const auto from : modes) {
        for (const auto to : modes) {
            if (from.target == to.target) continue;
            for (int round = 0; round < 5; ++round) {
                const auto previous = manager.request_mode(from.target);
                check(manager.confirm_firmware_mode(previous, from.ack), "initial mode");
                check(manager.allow_visual_outer_loop() == (from.target == ShootMode::SubjectTrack),
                      "initial permission");
                const auto current = manager.request_mode(to.target);
                check(current == previous + 1 && !manager.allow_visual_outer_loop(), "switch");
                check(!manager.confirm_firmware_mode(previous, to.ack) &&
                      !manager.confirm_firmware_mode(current, from.ack) &&
                      !manager.confirm_firmware_mode(current, FirmwareModeAck::Unknown) &&
                      !manager.allow_visual_outer_loop(), "invalid confirmation");
                check(manager.confirm_firmware_mode(current, to.ack) &&
                      manager.allow_visual_outer_loop() == (to.target == ShootMode::SubjectTrack) &&
                      !manager.outer_loop_controls_roll(), "mode permission");
                ++switches;
            }
        }
    }
    std::cout << "mode_switches=" << switches << "/30\n";
    check(switches == 30, "mode count");
}

Time report(const char* name, std::vector<Time>& ages, Time dropped) {
    std::sort(ages.begin(), ages.end());
    const auto rank = [&](std::size_t percent) {
        return ages.at((percent * ages.size() + 99) / 100 - 1);
    };
    const auto expired = std::count_if(ages.begin(), ages.end(), [](Time age) {
        return age > lifetime;
    });
    std::cout << name << " samples=" << ages.size() << " P50_ms=" << double(rank(50)) / ms
              << " P95_ms=" << double(rank(95)) / ms << " P99_ms=" << double(rank(99)) / ms
              << " dropped=" << dropped << " expired_pct=" << 100.0 * expired / ages.size() << '\n';
    return rank(95);
}

void latency() {
    common::BoundedQueue<Time> fifo(4, common::OverflowPolicy::DropOldest);
    common::LatestSlot<Time> latest;
    std::vector<Time> queued, fresh;
    Time frame = 0;
    // Sample at inference completion after one nominal frame period plus 60 ms.
    constexpr Time period = 1'000'000'000 / 30 + 60 * ms;
    for (Time cycle = 0; cycle < 300; ++cycle) {
        const Time start = cycle * period;
        while (frame * 1'000'000'000 / 30 <= start) {
            const Time captured = frame++ * 1'000'000'000 / 30;
            check(fifo.push(captured) && latest.publish(captured), "frame delivery");
        }
        Time oldest{};
        check(fifo.pop(oldest), "FIFO frame");
        const auto newest = latest.try_take();
        check(newest.has_value(), "latest frame");
        queued.push_back(start + period - oldest);
        fresh.push_back(start + period - *newest);
    }
    check(frame == queued.size() + fifo.dropped_count() + fifo.size() &&
          frame == fresh.size() + latest.superseded_count(), "frame accounting");
    const auto fifo95 = report("FIFO-4", queued, fifo.dropped_count());
    const auto slot95 = report("LatestSlot", fresh, latest.superseded_count());
    check(slot95 + 90 * ms <= fifo95, "P95 separation");
}

}  // namespace

int main() try {
    const auto start = std::chrono::steady_clock::now();
    Audit audit;
    int rounds = 0;
    struct Scenario {
        const char* name;
        void (*inject)(Audit&);
    };
    const Scenario scenarios[] = {
        {"stall", stall}, {"crossing", crossing}, {"late_result", late_result},
        {"transport", transport}, {"slow_media", slow_media}, {"protection", protection}
    };
    for (const auto& scenario : scenarios) {
        const int before = rounds;
        for (int i = 0; i < 10; ++i) {
            scenario.inject(audit);
            ++rounds;
        }
        std::cout << scenario.name << '=' << rounds - before << "/10\n";
    }
    std::cout << "fault_rounds=" << rounds << "/60 forbidden_nonzero=" << audit.forbidden
              << " unauthorized_revival=" << audit.revived << '\n';
    check(rounds == 60 && !audit.forbidden && !audit.revived, "fault matrix");
    modes_test();
    latency();
    const auto elapsed = std::chrono::steady_clock::now() - start;
    std::cout << "elapsed_us=" << std::chrono::duration_cast<std::chrono::microseconds>(elapsed).count()
              << '\n';
    check(elapsed < std::chrono::milliseconds(1500), "runtime");
    return 0;
} catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
}
