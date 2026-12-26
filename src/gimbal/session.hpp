#pragma once

#include "codec.hpp"

#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <stdexcept>

namespace pocket::xf {

// Pure protocol state. No device path, thread, autonomous command or retry.
class Session {
public:
    enum class Ack { idle, pending, accepted, rejected };

    // Restore the last known trigger levels, never infer them from attitude.
    void begin(const Tx& baseline) {
        if ((baseline.cmd >> 3) != 0) throw std::invalid_argument("command in baseline");
        for (auto value : baseline.value) {
            if (value != 0) throw std::invalid_argument("nonzero baseline");
        }
        disconnect();
        control_ = baseline;
        active_ = true;
    }

    void disconnect() {
        active_ = false;
        parser_.reset();
        last_.reset();
        received_ns_.reset();
        ack_ = Ack::idle;
        expected_ = 0;
        control_ = {};
    }

    // P1-A tests only the documented manual mode command. One request per issue.
    Request manual_once() {
        if (!active_ || ack_ == Ack::pending) throw std::logic_error("not ready");
        expected_ = 4;
        control_.cmd = static_cast<std::uint8_t>((control_.cmd + 1) & 7);
        Tx once = control_;
        once.cmd |= static_cast<std::uint8_t>(expected_ << 3);
        ack_ = Ack::pending;
        return encode(once);
    }

    Request heartbeat() const {
        if (!active_) throw std::logic_error("disconnected");
        return encode(control_);
    }

    bool push(std::uint8_t byte, std::uint64_t now_ns) {
        if (!active_) return false;
        auto rx = parser_.push(byte);
        if (!rx) return false;
        last_ = rx;
        received_ns_ = now_ns;
        if (ack_ == Ack::pending && rx->cmd_value == expected_) {
            if (rx->cmd_status == 2 || rx->hw != 0 || rx->mode == 3) {
                ack_ = Ack::rejected;
            } else if (rx->cmd_status == 1 && rx->mode == 4) {
                ack_ = Ack::accepted;
            }
        }
        return true;
    }

    Ack ack() const { return ack_; }
    const std::optional<Rx>& last() const { return last_; }
    std::optional<std::uint64_t> received_ns() const { return received_ns_; }
    std::size_t crc_errors() const { return parser_.crc_errors(); }

private:
    Parser parser_{};
    Tx control_{};
    bool active_{};
    std::optional<Rx> last_;
    std::optional<std::uint64_t> received_ns_;
    Ack ack_{Ack::idle};
    std::uint8_t expected_{};
};

class PendingWrite {
public:
    enum class Result { pending, complete, disconnected };
    explicit PendingWrite(const Request& bytes) : bytes_(bytes) {}

    // Each call performs at most one nonblocking write. Fatal errors discard
    // the unsent tail, which must never leak into a reconnected session.
    template<class Writer>
    Result step(Writer writer) {
        if (state_ != Result::pending) return state_;
        const auto remaining = bytes_.size() - offset_;
        const auto n = writer(bytes_.data() + offset_, remaining);
        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)) {
            return state_;
        }
        if (n <= 0 || static_cast<std::size_t>(n) > remaining) {
            return state_ = Result::disconnected;
        }
        offset_ += static_cast<std::size_t>(n);
        if (offset_ == bytes_.size()) state_ = Result::complete;
        return state_;
    }

private:
    Request bytes_;
    std::size_t offset_{};
    Result state_{Result::pending};
};

}  // namespace pocket::xf
