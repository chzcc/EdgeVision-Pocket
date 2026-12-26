#pragma once

#include <cstdint>
#include <optional>

namespace pocket::control {

// Single owner: serialize all calls in the control loop. All timestamps are
// local monotonic nanoseconds. A connection alone never grants motion.
class Gate {
public:
    void connect(std::uint64_t now_ns) {
        revoke(State::observing);
        last_event_ns_ = last_feedback_ns_ = now_ns;
        have_feedback_ = false;
    }

    void disconnect() { fault(); }

    void feedback(std::uint64_t now_ns, bool healthy) {
        // Check the previous gap before a new packet can mask a timeout.
        if (!advance(now_ns)) return;
        if (!healthy) {
            fault();
            return;
        }
        have_feedback_ = true;
        last_feedback_ns_ = now_ns;
    }

    void fault() {
        if (!faulted()) revoke(State::fault);
    }

    void cancel() {
        if (state_ == State::observing || state_ == State::armed) revoke(State::observing);
    }

    std::uint64_t epoch() const { return epoch_; }
    bool faulted() const { return state_ == State::fault; }

    bool arm(std::uint64_t epoch, std::uint64_t now_ns) {
        if (!advance(now_ns) || epoch != epoch_ || !have_feedback_ ||
            state_ != State::observing) return false;
        armed_ns_ = now_ns;
        state_ = State::armed;
        return true;
    }

    bool submit(std::uint64_t epoch, std::int16_t pitch, std::uint64_t source_ns,
                std::uint64_t expires_ns) {
        if (state_ != State::armed || epoch != epoch_ || source_ns < armed_ns_) return false;
        if (intent_ && source_ns <= intent_->source_ns) return false;
        if (expires_ns <= source_ns || expires_ns <= last_event_ns_ ||
            (intent_ && source_ns >= intent_->expires_ns)) {
            cancel();
            return false;
        }
        intent_ = Intent{pitch, source_ns, expires_ns};
        return true;
    }

    std::int16_t decide(std::uint64_t now_ns, std::uint64_t expirations) {
        if (!advance(now_ns) || state_ != State::armed) return 0;
        if (expirations > 1 || (intent_ && intent_->source_ns > now_ns)) {
            cancel();  // Never catch up by resending a skipped motion.
            return 0;
        }
        if (expirations == 0 || !intent_) return 0;
        return intent_->pitch;
    }

private:
    enum class State { offline, observing, armed, fault };
    struct Intent {
        std::int16_t pitch;
        std::uint64_t source_ns;
        std::uint64_t expires_ns;
    };

    void revoke(State next) {
        ++epoch_;
        intent_.reset();
        state_ = next;
    }

    bool advance(std::uint64_t now_ns) {
        if (state_ == State::offline || faulted()) return false;
        if (now_ns < last_event_ns_ || now_ns - last_feedback_ns_ >= feedback_timeout_ns) {
            fault();
            return false;
        }
        last_event_ns_ = now_ns;
        if (intent_ && now_ns >= intent_->expires_ns) cancel();
        return true;
    }

    static constexpr std::uint64_t feedback_timeout_ns = 30'000'000;
    State state_{State::offline};
    std::uint64_t epoch_{};
    std::uint64_t last_event_ns_{};
    std::uint64_t last_feedback_ns_{};
    std::uint64_t armed_ns_{};
    bool have_feedback_{};
    std::optional<Intent> intent_;
};

}  // namespace pocket::control
