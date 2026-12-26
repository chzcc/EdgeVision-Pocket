#include "control/gate.hpp"

#include <cstdint>
#include <iostream>
#include <stdexcept>

namespace {

using pocket::control::Gate;
constexpr std::uint64_t ms = 1'000'000;

void require(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
}

struct Counts {
    int after_cancel{};
    int after_timeout{};
    int after_overrun{};
};

// Positive control before every revocation: returning zero unconditionally must fail.
void activate(Gate& gate, std::uint64_t t) {
    gate.connect(t);
    require(!gate.arm(gate.epoch(), t), "armed before first reply");
    gate.feedback(t, true);
    require(gate.arm(gate.epoch(), t), "failed to arm");
    require(gate.submit(gate.epoch(), -7, t, t + 50 * ms), "failed to submit");
    require(gate.decide(t, 0) == 0 && gate.decide(t, 1) == -7, "initial tick");
}

void cancellation(std::uint64_t t, Counts& counts) {
    Gate gate;
    activate(gate, t);
    const auto old = gate.epoch();
    gate.cancel();
    require(!gate.faulted() && old != gate.epoch(), "cancel epoch");
    counts.after_cancel += gate.decide(t + ms, 1) != 0;
    require(!gate.arm(old, t + ms), "late arm");
    require(gate.arm(gate.epoch(), t + 2 * ms), "explicit rearm");
    require(!gate.submit(old, 9, t + 3 * ms, t + 15 * ms), "late callback");
    require(!gate.submit(gate.epoch(), 8, t + ms, t + 15 * ms), "pre-arm frame");
    counts.after_cancel += gate.decide(t + 3 * ms, 1) != 0;
    require(gate.submit(gate.epoch(), 5, t + 4 * ms, t + 10 * ms), "fresh callback");
    require(gate.decide(t + 4 * ms, 1) == 5, "fresh authorization");
}

void expiry(std::uint64_t t, Counts& counts) {
    Gate gate;
    activate(gate, t);
    const auto old = gate.epoch();
    require(gate.submit(old, 2, t + ms, t + 12 * ms), "second frame");
    require(!gate.submit(old, 3, t + ms, t + 99 * ms), "duplicate renewal");
    require(!gate.submit(old, 4, t, t + 99 * ms), "reordered frame");
    require(gate.decide(t + 12 * ms - 1, 1) == 2, "premature expiry");
    counts.after_timeout += gate.decide(t + 12 * ms, 1) != 0;
    require(!gate.faulted() && gate.epoch() != old, "intent expiry");
    require(!gate.submit(old, 8, t + 13 * ms, t + 18 * ms), "late intent");
    counts.after_timeout += gate.decide(t + 14 * ms, 1) != 0;

    activate(gate, t);
    const auto epoch = gate.epoch();
    require(gate.decide(t + 30 * ms - 1, 1) == -7, "premature reply timeout");
    counts.after_timeout += gate.decide(t + 30 * ms, 1) != 0;
    gate.feedback(t + 31 * ms, true);
    gate.cancel();
    require(gate.faulted() && gate.epoch() != epoch, "lost fault priority");
    require(!gate.arm(gate.epoch(), t + 31 * ms), "rearmed during fault");
    counts.after_timeout += gate.decide(t + 32 * ms, 1) != 0;
}

void missed_ticks(std::uint64_t t, Counts& counts) {
    Gate gate;
    activate(gate, t);
    const auto old = gate.epoch();
    counts.after_overrun += gate.decide(t + 20 * ms, 2) != 0;
    require(gate.epoch() != old && !gate.faulted(), "overrun epoch");
    gate.feedback(t + 21 * ms, true);
    require(!gate.submit(old, 5, t + 21 * ms, t + 40 * ms), "expired epoch");
    counts.after_overrun += gate.decide(t + 22 * ms, 1) != 0;
}

void connection_cases() {
    Gate gate;
    require(!gate.arm(gate.epoch(), 0) && gate.decide(0, 1) == 0, "offline motion");
    gate.connect(0);
    require(gate.decide(29 * ms, 1) == 0 && !gate.faulted(), "awaiting first packet");
    gate.feedback(30 * ms, true);
    require(gate.faulted(), "late first reply hid timeout");
    activate(gate, 100 * ms);
    const auto old = gate.epoch();
    gate.disconnect();
    require(gate.faulted() && gate.epoch() != old, "disconnect");
    gate.connect(102 * ms);
    require(!gate.faulted() && !gate.arm(gate.epoch(), 102 * ms), "stale feedback");
    gate.feedback(103 * ms, true);
    require(!gate.arm(old, 103 * ms) && gate.decide(103 * ms, 1) == 0, "reconnect");
    require(gate.arm(gate.epoch(), 104 * ms), "new connection");
    require(!gate.submit(old, 7, 105 * ms, 110 * ms), "old connection frame");
    gate.feedback(106 * ms, false);
    gate.cancel();
    require(gate.faulted() && gate.decide(107 * ms, 1) == 0, "bad status");

    activate(gate, 200 * ms);
    gate.feedback(230 * ms, true);
    require(gate.faulted() && gate.decide(231 * ms, 1) == 0, "late reply hid timeout");
    activate(gate, 300 * ms);
    gate.fault();
    require(gate.faulted() && gate.decide(301 * ms, 1) == 0, "explicit fault");
    activate(gate, 400 * ms);
    require(gate.decide(399 * ms, 1) == 0 && gate.faulted(), "clock rollback");
    activate(gate, 500 * ms);
    require(gate.submit(gate.epoch(), 4, 510 * ms, 520 * ms), "queue future frame");
    require(gate.decide(501 * ms, 1) == 0 && gate.decide(511 * ms, 1) == 0,
            "future frame revived");
}

}  // namespace

int main() {
    try {
        connection_cases();
        Counts counts;
        for (std::uint64_t i = 0; i < 10; ++i) {
            const auto t = i * 1'000'000'001;
            cancellation(t, counts);
            expiry(t, counts);
            missed_ticks(t, counts);
        }
        std::cout << "gate_simulated rounds=10 post_cancel_nonzero=" << counts.after_cancel
                  << " post_timeout_nonzero=" << counts.after_timeout
                  << " post_overrun_nonzero=" << counts.after_overrun << '\n';
        require(counts.after_cancel + counts.after_timeout + counts.after_overrun == 0,
                "unexpected nonzero motion");
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
    return 0;
}
