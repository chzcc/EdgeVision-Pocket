#include "common/bounded_queue.hpp"
#include "common/latest_slot.hpp"
#include "control/gate.hpp"
#include "gimbal/codec.hpp"
#include "tracking/byte_tracker.hpp"
#include "tracking/subject_selector.hpp"

#if defined(POCKET_HAS_X5_SDK) && POCKET_HAS_X5_SDK
#include "inference/bpu_yolo.hpp"
#include "media/x5_camera.hpp"
#endif

#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <charconv>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <csignal>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <iterator>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <thread>
#include <utility>
#include <vector>

#include <fcntl.h>
#include <poll.h>
#include <pty.h>
#include <sys/timerfd.h>
#include <termios.h>
#include <unistd.h>

namespace {

using namespace pocket;
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using Stamp = std::uint64_t;
namespace fs = std::filesystem;

constexpr Stamp tick_ns = 10'000'000;
constexpr Stamp max_age_ns = 150'000'000;
constexpr auto default_model = "/app/pydev_demo/02_detection_sample/02_ultralytics_yolo11/"
                               "yolo11n_detect_bayese_640x640_nv12.bin";

std::atomic<bool> interrupted{false};
static_assert(std::atomic<bool>::is_always_lock_free);
void interrupt(int) { interrupted.store(true, std::memory_order_relaxed); }

Stamp mono_ns() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch()).count();
}

double ms(Stamp ns) { return ns / 1e6; }

enum class Fault { none, frame_stale, uart_timeout, crc_error, soft_limit, subject_lost, estop_cancel };
constexpr std::array fault_types{Fault::frame_stale, Fault::uart_timeout, Fault::crc_error,
                                 Fault::soft_limit, Fault::subject_lost, Fault::estop_cancel};
constexpr std::array fault_names{"frame_stale", "uart_timeout", "crc_error",
                                  "soft_limit", "subject_lost", "estop_cancel"};

bool peer_fault(Fault fault) {
    return fault == Fault::uart_timeout || fault == Fault::crc_error || fault == Fault::soft_limit;
}

bool moving(control::AxisRates rates) { return rates.pitch || rates.yaw; }

void sys_ok(int result, const char* action) {
    if (result < 0) throw std::system_error(errno, std::generic_category(), action);
}

class Fd {
public:
    Fd() = default;
    ~Fd() { if (fd >= 0) close(fd); }
    Fd(const Fd&) = delete;
    Fd& operator=(const Fd&) = delete;
    int fd{-1};
};

void configure_fd(int fd) {
    sys_ok(fcntl(fd, F_SETFL, O_NONBLOCK), "PTY nonblocking");
    sys_ok(fcntl(fd, F_SETFD, FD_CLOEXEC), "PTY close-on-exec");
}

template<class Packet>
void write_packet(int fd, const Packet& packet) {
    ssize_t count;
    do {
        count = write(fd, packet.data(), packet.size());
    } while (count < 0 && errno == EINTR);
    if (count != static_cast<ssize_t>(packet.size()))
        throw std::runtime_error("incomplete PTY packet write");
}

template<class Packet, class Handler>
void drain_packets(int fd, Packet& packet, std::size_t& used, Handler handle) {
    for (;;) {
        const auto count = read(fd, packet.data() + used, packet.size() - used);
        if (count < 0 && errno == EINTR) continue;
        if (count < 0 && errno == EAGAIN) return;
        if (count <= 0) throw std::runtime_error("PTY packet read failed");
        used += static_cast<std::size_t>(count);
        if (used != packet.size()) continue;
        used = 0;
        handle(packet);
    }
}

xf::Request request(control::AxisRates rates, std::uint32_t sequence) {
    xf::Tx tx{};
    tx.ctrl = {0x90, 0x90, 0x00};
    tx.value = {0, rates.pitch, rates.yaw};
    tx.camera[0] = sequence;  // PTY-only correlation field.
    return xf::encode(tx);
}

xf::Reply reply(std::uint32_t sequence, std::int16_t yaw_cdeg, bool corrupt) {
    xf::Reply packet{0xb5, 0x9a, 0x26, 0, 0x19};
    // Echo the sequence in an unused mock attitude field. The joint-yaw word
    // starts at byte 22 in an XF(A5) reply.
    packet[12] = static_cast<std::uint8_t>(sequence);
    packet[13] = static_cast<std::uint8_t>(sequence >> 8);
    const auto yaw_word = static_cast<std::uint16_t>(yaw_cdeg);
    packet[22] = static_cast<std::uint8_t>(yaw_word);
    packet[23] = static_cast<std::uint8_t>(yaw_word >> 8);
    std::uint16_t crc = 0;
    for (std::size_t i = 0; i < packet.size() - 2; ++i) {
        crc ^= static_cast<std::uint16_t>(packet[i] << 8);
        for (int bit = 0; bit < 8; ++bit) {
            crc = static_cast<std::uint16_t>((crc << 1) ^ ((crc & 0x8000) ? 0x1021 : 0));
        }
    }
    packet[24] = static_cast<std::uint8_t>(crc >> 8);
    packet[25] = static_cast<std::uint8_t>(crc ^ (corrupt ? 1 : 0));
    return packet;
}

control::GateConfig gate_config(Fault fault) {
    control::GateConfig config{};
    config.allowed = {true, true};
    config.yaw = {30, 200, -2500, 2500, true};
    // The timeout trial suppresses writes while its previous reply is missing.
    // The larger-than-one-tick bound still lets Gate independently latch timeout.
    if (fault == Fault::uart_timeout) config.feedback_timeout_ns = 35'000'000;
    return config;
}

struct Trigger {
    Stamp ns{};
    std::uint32_t first_post_sequence{};
};

struct WireFrame {
    Stamp received_ns;
    bool nonzero;
    bool zero_packet;
};

struct FaultResult {
    bool passed{};
    std::optional<double> revoke_latency_ms;
    std::size_t post_revoke_nonzero{};
    bool observing{};
};

class PtyControl {
public:
    explicit PtyControl(std::size_t expected_ticks, Fault fault = Fault::none, int yaw_sign = 1)
        : fault_(fault), yaw_sign_(yaw_sign), gate_(gate_config(fault)) {
        ages.reserve(expected_ticks);
        wire_.reserve(expected_ticks);
        sys_ok(openpty(&master_.fd, &slave_.fd, nullptr, nullptr, nullptr), "openpty");
        termios settings{};
        sys_ok(tcgetattr(slave_.fd, &settings), "PTY get termios");
        cfmakeraw(&settings);
        sys_ok(tcsetattr(slave_.fd, TCSANOW, &settings), "PTY set raw");
        configure_fd(master_.fd);
        configure_fd(slave_.fd);
        timer_.fd = timerfd_create(CLOCK_MONOTONIC, TFD_CLOEXEC);
        sys_ok(timer_.fd, "timerfd_create");
        peer_ = std::thread([this] {
            try {
                peer_loop();
            } catch (const std::exception& error) {
                fail("PTY peer", error);
            }
        });
        try {
            worker_ = std::thread([this] {
                try {
                    control_loop();
                } catch (const std::exception& error) {
                    fail("PTY control", error);
                }
            });
        } catch (...) {
            peer_stop_ = true;
            peer_.join();
            throw;
        }
    }

    ~PtyControl() { stop(); }

    bool publish(Stamp received_ns) {
        std::unique_lock<std::mutex> lock(result_mutex_);
        result_ready_.wait(lock, [this] { return !pending_ || failed_; });
        if (failed_) return false;
        pending_ = received_ns;
        return true;
    }

    void finish() {
        {
            std::unique_lock<std::mutex> lock(result_mutex_);
            result_ready_.wait(lock, [this] { return !pending_ || failed_; });
        }
        stop();
        // The slave has drained every submitted request. Collect the last reply.
        if (!failed_) {
            try {
                read_replies();
                if (reply_used_) throw std::runtime_error("truncated final PTY reply");
            } catch (const std::exception& error) {
                fail("PTY final reply", error);
            }
        }
    }

    bool valid_round() const {
        return !failed_ && tx_frames && wire_.size() == tx_frames && valid_replies_ == tx_frames &&
            std::all_of(wire_.begin(), wire_.end(), [](const auto& frame) { return frame.zero_packet; });
    }

    FaultResult fault_result() const {
        FaultResult result{};
        const auto trigger = peer_fault(fault_) ? peer_trigger_ : local_trigger_;
        std::size_t post_frames = 0;
        std::size_t recovered_frames = 0;
        for (std::size_t i = 0; i < wire_.size(); ++i) {
            const auto& frame = wire_[i];
            const auto sequence = i + 1;
            const bool is_post = (fault_ == Fault::frame_stale && expires_)
                ? (frame.received_ns >= expires_)
                : (trigger.ns && sequence >= trigger.first_post_sequence);
            if (!is_post) continue;
            ++post_frames;
            result.post_revoke_nonzero += frame.nonzero;
            if (frame.zero_packet && !result.revoke_latency_ms && frame.received_ns >= trigger.ns)
                result.revoke_latency_ms = ms(frame.received_ns - trigger.ns);
            if (frame.zero_packet && recovery_sequence_ && sequence >= recovery_sequence_) ++recovered_frames;
        }
        result.observing = observing_ && recovered_frames >= 5;
        const bool post_packets_clean = trigger.ns && post_frames && result.post_revoke_nonzero == 0;
        const bool motion_seen = first_motion_ && first_motion_ < trigger.first_post_sequence &&
            first_motion_ <= wire_.size() && wire_[first_motion_ - 1].nonzero;
        result.passed = !failed_ && trigger.ns && motion_seen && evidence_ && result.observing &&
            wire_.size() == tx_frames && result.revoke_latency_ms && post_packets_clean && !raw_gate_violation_;
        return result;
    }

    std::atomic<bool> trial_done{false};
    std::vector<Stamp> ages;  // Read after finish().
    std::size_t tx_frames{};
    std::size_t tx_over_20ms{};

private:
    void fail(const char* side, const std::exception& error) {
        {
            std::lock_guard<std::mutex> lock(result_mutex_);
            failed_ = true;
        }
        result_ready_.notify_all();
        trial_done = true;
        std::cerr << side << ": " << error.what() << '\n';
    }

    void stop() {
        control_stop_ = true;
        if (worker_.joinable()) worker_.join();
        peer_stop_ = true;
        if (peer_.joinable()) peer_.join();
    }

    void peer_loop() {
        xf::Request packet{};
        std::size_t used = 0;
        for (;;) {
            pollfd ready{slave_.fd, POLLIN, 0};
            const auto count = poll(&ready, 1, 10);
            if (count < 0 && errno == EINTR) continue;
            sys_ok(count, "PTY peer poll");
            if (ready.revents & (POLLERR | POLLHUP | POLLNVAL))
                throw std::runtime_error("PTY slave disconnected");
            if (!count && peer_stop_) {
                if (used) throw std::runtime_error("truncated PTY request");
                return;
            }
            if (!count) continue;
            drain_packets(slave_.fd, packet, used, [this](const auto& raw) {
                const auto received = mono_ns();
                const auto tx = xf::decode_tx(raw);
                if (!tx || tx->camera[0] != wire_.size() + 1)
                    throw std::runtime_error("PTY request CRC/framing/sequence");
                const auto [roll, pitch, yaw] = tx->value;
                if (roll || raw != request({pitch, yaw}, tx->camera[0]))
                    throw std::runtime_error("unexpected PTY command fields");
                const bool nonzero = roll || pitch || yaw;
                wire_.push_back({received, nonzero, raw == request({}, tx->camera[0])});
                if (nonzero && peer_fault(fault_) && !peer_trigger_.ns)
                    peer_trigger_ = {received, tx->camera[0] + 1};
                const bool injecting = peer_trigger_.ns && !recovery_requested_;
                if (injecting && fault_ == Fault::uart_timeout) return;
                const std::int16_t limit = injecting && fault_ == Fault::soft_limit ? yaw_sign_ * 2500 : 0;
                write_packet(slave_.fd, reply(tx->camera[0], limit, injecting && fault_ == Fault::crc_error));
            });
        }
    }

    void read_replies() {
        drain_packets(master_.fd, reply_buffer_, reply_used_, [this](const auto& raw) {
            const auto response = xf::decode_rx(raw);
            if (!response) {
                gate_.fault();
                if (fault_ == Fault::crc_error && first_motion_) evidence_ = true;
                if (fault_ != Fault::crc_error || !first_motion_ || recovery_requested_)
                    throw std::runtime_error("unexpected PTY reply CRC failure");
                return;
            }
            const auto& [pitch_rate, roll_rate, yaw_rate, echo, pitch_att, yaw_att,
                         pitch_joint, roll_joint, yaw_joint] = response->data;
            const auto now = mono_ns();
            const bool healthy = response->fw == 0x26 && response->hw == 0 && response->inv == 1 &&
                response->mode == 4 && response->temp_ready && response->cmd_status == 0;
            if (!healthy) throw std::runtime_error("unhealthy PTY feedback");
            const auto echo_seq = static_cast<std::uint16_t>(echo);
            if (echo_seq == static_cast<std::uint16_t>(tx_frames)) fresh_feedback_ = true;
            ++valid_replies_;
            const control::JointAngles joints{pitch_joint, yaw_joint};
            const auto before = gate_.epoch();
            gate_.feedback(now, healthy, joints);
            if (!gate_.faulted()) last_healthy_ns_ = now;
            if (fault_ == Fault::soft_limit && first_motion_ && !recovery_requested_ &&
                joints.yaw_cdeg == yaw_sign_ * 2500 && gate_.epoch() != before && !gate_.faulted())
                evidence_ = true;
        });
    }

    void arm_trial(Stamp now) {
        if (!fresh_feedback_ || !gate_.arm(gate_.epoch(), now)) return;
        armed_epoch_ = gate_.epoch();
        expires_ = now + max_age_ns + 1;
        if (!gate_.submit(armed_epoch_, trial_rates(), now, expires_))
            throw std::runtime_error("could not establish PTY motion intent");
        if (fault_ != Fault::subject_lost) return;
        selector_.reset_session(1);
        const auto selection = selector_.select({20, 20}, {640, 360, 640, 360},
                                                {{1, 0, 0.95f, 10, 10, 30, 30, 2, 2}}, now);
        if (selection.status != tracking::SelectStatus::Selected)
            throw std::runtime_error("could not establish PTY subject selection");
        selected_epoch_ = selection.epoch;
    }

    control::AxisRates trial_rates() const { return {10, static_cast<std::int16_t>(yaw_sign_ * 10)}; }

    void inject_local(Stamp now, std::uint32_t sequence) {
        if (local_trigger_.ns) return;
        if (fault_ == Fault::frame_stale && now >= expires_) {
            // Natural intent expiry. The clock crossing marks the audit boundary.
            local_trigger_ = {expires_, sequence};
        } else if (fault_ == Fault::subject_lost) {
            local_trigger_ = {now, sequence};
            const auto update = selector_.update(1, selected_epoch_, now, now, {});
            if (update.status == tracking::UpdateStatus::TargetLost && gate_.epoch() == armed_epoch_) {
                gate_.cancel();
                evidence_ = gate_.epoch() != armed_epoch_;
            }
        } else if (fault_ == Fault::estop_cancel) {
            local_trigger_ = {now, sequence};
            if (gate_.epoch() == armed_epoch_) {
                gate_.cancel();
                evidence_ = gate_.epoch() != armed_epoch_;
            }
        }
    }

    control::AxisRates decide(Stamp now, std::uint64_t ticks, std::uint32_t sequence) {
        if (fault_ != Fault::none && !armed_epoch_) arm_trial(now);
        if (first_motion_ && !peer_fault(fault_)) inject_local(now, sequence);

        auto rates = gate_.decide(now, ticks);
        if (first_motion_ && gate_.faulted() && moving(rates)) raw_gate_violation_ = true;
        if (first_motion_ && fault_ == Fault::frame_stale && now >= expires_ && moving(rates))
            raw_gate_violation_ = true;
        if (first_motion_ && fault_ == Fault::uart_timeout && !recovery_requested_ && gate_.faulted() &&
            now - last_healthy_ns_ >= gate_config(fault_).feedback_timeout_ns)
            evidence_ = !moving(rates);
        if (first_motion_ && fault_ == Fault::frame_stale && !recovery_requested_) {
            if (now < expires_ && gate_.epoch() != armed_epoch_) early_revoke_ = true;
            if (local_trigger_.ns && !early_revoke_ && !gate_.faulted() && gate_.epoch() != armed_epoch_)
                evidence_ = true;
        }

        if (evidence_ && !revoke_sequence_) revoke_sequence_ = sequence;
        if (revoke_sequence_ && !recovery_requested_ && sequence >= revoke_sequence_ + 5) {
            recovery_requested_ = true;
            recovery_sequence_ = sequence;
            gate_.connect(now);
            selector_.cancel();
            fresh_feedback_ = false;
            rates = {};
        }
        if (recovery_sequence_ && sequence > recovery_sequence_) {
            // Neither an old epoch nor a fresh timestamp in the new epoch grants
            // motion after recovery. An explicit arm would be required.
            const bool observing = fresh_feedback_ && !gate_.faulted() &&
                !gate_.submit(armed_epoch_, trial_rates(), now, now + max_age_ns) &&
                !gate_.submit(gate_.epoch(), trial_rates(), now, now + max_age_ns);
            recovery_feedback_ = observing ? recovery_feedback_ + 1 : 0;
            observing_ = recovery_feedback_ >= 5;
        }

        // Never issue a new motion packet while the previous request lacks a
        // healthy reply. Gate still advances and independently latches timeout.
        if (moving(rates) && !fresh_feedback_) return {};
        return rates;
    }

    void control_loop() {
        const itimerspec interval{{0, static_cast<long>(tick_ns)}, {0, static_cast<long>(tick_ns)}};
        sys_ok(timerfd_settime(timer_.fd, 0, &interval, nullptr), "timerfd_settime");
        gate_.connect(mono_ns());
        Stamp previous_tx = 0;
        while (!control_stop_ && !failed_) {
            std::uint64_t ticks = 0;
            const auto count = read(timer_.fd, &ticks, sizeof ticks);
            if (count < 0 && errno == EINTR) continue;
            if (count != static_cast<ssize_t>(sizeof ticks) || !ticks)
                throw std::runtime_error("incomplete timerfd read");
            if (control_stop_ || failed_) break;

            std::optional<Stamp> frame;
            {
                std::lock_guard<std::mutex> lock(result_mutex_);
                frame = pending_;
            }
            fresh_feedback_ = false;
            read_replies();
            const auto sequence = static_cast<std::uint32_t>(tx_frames + 1);
            auto rates = decide(mono_ns(), ticks, sequence);
            auto packet = request(rates, sequence);
            if (moving(rates) && !gate_.valid_for_write(mono_ns(), rates)) {
                rates = {};
                packet = request(rates, sequence);
            }
            write_packet(master_.fd, packet);
            const auto done = mono_ns();
            ++tx_frames;
            tx_over_20ms += previous_tx && done - previous_tx > 2 * tick_ns;
            previous_tx = done;
            if (moving(rates) && !first_motion_) first_motion_ = sequence;
            if (frame) {
                ages.push_back(done - *frame);
                {
                    std::lock_guard<std::mutex> lock(result_mutex_);
                    pending_.reset();
                }
                result_ready_.notify_one();
            }
            if (observing_) trial_done = true;
        }
    }

    const Fault fault_;
    const int yaw_sign_;
    control::Gate gate_;
    tracking::SubjectSelector selector_;
    Fd master_, slave_, timer_;
    std::atomic<bool> control_stop_{false}, peer_stop_{false}, failed_{false}, recovery_requested_{false};
    std::vector<WireFrame> wire_;
    Trigger peer_trigger_, local_trigger_;
    std::thread peer_, worker_;
    std::mutex result_mutex_;
    std::condition_variable result_ready_;
    std::optional<Stamp> pending_;
    xf::Reply reply_buffer_{};
    std::size_t reply_used_{}, valid_replies_{};
    std::uint64_t armed_epoch_{}, selected_epoch_{};
    Stamp expires_{}, last_healthy_ns_{};
    std::uint32_t first_motion_{}, revoke_sequence_{}, recovery_sequence_{};
    unsigned recovery_feedback_{};
    bool fresh_feedback_{}, evidence_{}, observing_{}, early_revoke_{}, raw_gate_violation_{};
};

struct Frame {
    Frame(Stamp stamp, std::atomic<std::size_t>& stale_drops, std::atomic<Stamp>& cutoff_ns)
        : received_ns(stamp), stale_drops(stale_drops), cutoff_ns(cutoff_ns) {}
    ~Frame() {
        if (claimed) return;
        const Stamp cutoff = cutoff_ns.load(std::memory_order_acquire);
        const Stamp end_ns = cutoff ? std::min(mono_ns(), cutoff) : mono_ns();
        if (end_ns >= received_ns && end_ns - received_ns > max_age_ns) ++stale_drops;
    }

    Stamp received_ns;
    std::atomic<std::size_t>& stale_drops;
    std::atomic<Stamp>& cutoff_ns;
    bool claimed{};
    std::vector<std::uint8_t> pixels;
};

class FrameInput {
public:
    explicit FrameInput(bool fifo) : fifo_(fifo) {}

    std::unique_ptr<Frame> make(Stamp stamp) { return std::make_unique<Frame>(stamp, stale_drops, cutoff_ns_); }

    void publish(std::unique_ptr<Frame> frame) {
        if (fifo_) {
            queue_.push(std::move(frame));
        } else {
            {
                std::lock_guard<std::mutex> lock(mutex_);
                slot_.publish(std::move(frame));
                pending_ = true;
            }
            ready_.notify_one();
        }
        ++produced;
    }

    std::unique_ptr<Frame> take() {
        std::unique_ptr<Frame> next;
        if (fifo_) {
            queue_.pop(next);
        } else {
            std::unique_lock<std::mutex> lock(mutex_);
            ready_.wait(lock, [this] { return pending_ || finished_; });
            if (auto item = slot_.try_take()) next = std::move(*item);
            pending_ = false;
        }
        if (next) {
            next->claimed = true;
            ++taken;
        }
        return next;
    }

    void finish() {
        Stamp expected = 0;
        cutoff_ns_.compare_exchange_strong(expected, mono_ns(), std::memory_order_release);
        if (fifo_) {
            queue_.stop();
        } else {
            {
                std::lock_guard<std::mutex> lock(mutex_);
                finished_ = true;  // Let the consumer drain the last slot.
            }
            ready_.notify_one();
        }
    }

    std::size_t dropped() const { return fifo_ ? queue_.dropped_count() : slot_.superseded_count(); }
    std::size_t queued() const { return fifo_ ? queue_.size() : static_cast<std::size_t>(pending_); }

    std::atomic<std::size_t> stale_drops{0};
    std::size_t produced{};  // Read after producer joins.
    std::size_t taken{};     // Read on the consumer thread.

private:
    const bool fifo_;
    std::atomic<Stamp> cutoff_ns_{0};
    common::BoundedQueue<std::unique_ptr<Frame>> queue_{4};
    common::LatestSlot<std::unique_ptr<Frame>> slot_;
    std::mutex mutex_;
    std::condition_variable ready_;
    bool pending_{}, finished_{};
};

template<class Produce, class Process>
void run_pipeline(FrameInput& input, Produce produce, Process process) {
    std::atomic<bool> stop{false};
    std::exception_ptr failure;
    std::thread producer([&] {
        try {
            produce(stop);
        } catch (...) {
            failure = std::current_exception();
        }
        input.finish();
    });
    try {
        while (auto frame = input.take()) process(*frame);
    } catch (...) {
        stop = true;
        producer.join();
        throw;
    }
    producer.join();
    if (failure) std::rethrow_exception(failure);
}

struct Options {
    std::string mode;
    fs::path out;
    std::string model = default_model;
    unsigned duration{}, rounds{}, trials{};
};

unsigned parse_positive(std::string_view value) {
    unsigned number = 0;
    const auto parsed = std::from_chars(value.data(), value.data() + value.size(), number);
    if (parsed.ec != std::errc{} || parsed.ptr != value.data() + value.size() || !number)
        throw std::invalid_argument("expected a positive integer: " + std::string(value));
    return number;
}

Options options(int argc, char** argv) {
    Options opts;
    bool model_set = false;
    for (int i = 1; i < argc; ++i) {
        const std::string_view arg = argv[i];
        if (++i == argc || !*argv[i]) throw std::invalid_argument("missing value for " + std::string(arg));
        const std::string_view value = argv[i];
        if (arg == "--mode" && opts.mode.empty()) opts.mode = value;
        else if (arg == "--out" && opts.out.empty()) opts.out = value;
        else if (arg == "--duration" && !opts.duration) opts.duration = parse_positive(value);
        else if (arg == "--rounds" && !opts.rounds) opts.rounds = parse_positive(value);
        else if (arg == "--trials" && !opts.trials) opts.trials = parse_positive(value);
        else if (arg == "--model" && !model_set) {
            opts.model = value;
            model_set = true;
        } else {
            throw std::invalid_argument("unknown or duplicate option: " + std::string(arg));
        }
    }
    const bool faults = opts.mode == "faults" && opts.trials && !opts.duration && !opts.rounds && !model_set;
    const bool latency = (opts.mode == "ab" || opts.mode == "live") && opts.duration && opts.rounds &&
        !opts.trials && (!model_set || opts.mode == "live");
    if (opts.out.empty() || !(faults || latency))
        throw std::invalid_argument("use --mode ab|live --duration S --rounds R --out DIR [--model PATH], "
                                    "or --mode faults --trials N --out DIR");
    return opts;
}

std::ofstream output(const fs::path& path) {
    std::ofstream out(path);
    out.exceptions(std::ios::failbit | std::ios::badbit);
    out << std::setprecision(9);
    return out;
}

struct Percentiles {
    double p50{}, p95{}, p99{}, max{};
};

template<class T>
Percentiles percentiles(std::vector<T> values) {
    if (values.empty()) return {};
    std::sort(values.begin(), values.end());
    const auto p = [&](double fraction) {
        return static_cast<double>(values[static_cast<std::size_t>(std::ceil(fraction * values.size())) - 1]);
    };
    return {p(.50), p(.95), p(.99), static_cast<double>(values.back())};
}

struct Latency {
    std::size_t processed{}, dropped{}, remaining{}, stale_processed{}, stale_dropped{};
    std::size_t tx_frames{}, tx_over_20ms{};
    Percentiles age;
    bool valid{};

    std::size_t stale() const { return stale_processed + stale_dropped; }
    double stale_rate(std::size_t produced) const {
        return produced ? static_cast<double>(stale()) / produced : 0;
    }
};

Latency measure(const FrameInput& input, const PtyControl& ctl) {
    const auto p = percentiles(ctl.ages);
    Latency result;
    result.age = {p.p50 / 1e6, p.p95 / 1e6, p.p99 / 1e6, p.max / 1e6};
    result.processed = ctl.ages.size();
    result.dropped = input.dropped();
    const bool tx_accounted = input.taken >= result.processed;
    result.remaining = input.queued();
    if (tx_accounted) result.remaining += input.taken - result.processed;
    result.stale_processed = std::count_if(ctl.ages.begin(), ctl.ages.end(),
                                           [](Stamp age) { return age > max_age_ns; });
    result.stale_dropped = input.stale_drops;
    result.tx_frames = ctl.tx_frames;
    result.tx_over_20ms = ctl.tx_over_20ms;
    result.valid = !interrupted && ctl.valid_round() && result.processed && tx_accounted &&
        !result.remaining && input.produced == result.processed + result.dropped + result.remaining &&
        result.stale_dropped <= result.dropped;
    return result;
}

void deliver(PtyControl& ctl, const Frame& frame) {
    if (!ctl.publish(frame.received_ns)) throw std::runtime_error("PTY stopped before frame TX");
}

// The same fields are emitted in each CSV row and its JSON counterpart.
struct Metrics {
    using Value = std::pair<const char*, double>;
    std::vector<Value> values;

    void add(const char* name, double value) { values.emplace_back(name, value); }

    void ages(const Latency& latency, std::size_t produced) {
        add("p50_ms", latency.age.p50);
        add("p95_ms", latency.age.p95);
        add("p99_ms", latency.age.p99);
        add("max_ms", latency.age.max);
        add("stale_over_150ms", latency.stale());
        add("stale_rate", latency.stale_rate(produced));
        add("stale_processed", latency.stale_processed);
        add("stale_dropped", latency.stale_dropped);
        add("tx_frames", latency.tx_frames);
        add("tx_over_20ms", latency.tx_over_20ms);
    }

    void csv(std::ostream& out, bool header) const {
        for (const auto& [name, value] : values) {
            out << ',';
            if (header) out << name;
            else out << value;
        }
        out << '\n';
    }

    void json(std::ostream& out) const {
        for (std::size_t i = 0; i < values.size(); ++i) {
            if (i) out << ',';
            const auto& [name, value] = values[i];
            out << '"' << name << "\":" << value;
        }
    }
};

std::size_t expected_ticks(unsigned seconds) { return std::min(seconds, 60u) * 110 + 30; }

Metrics run_ab_round(const Options& opts, bool fifo, bool stall) {
    FrameInput input(fifo);
    const auto target = std::uint64_t{opts.duration} * 30;
    Latency stats;
    try {
        PtyControl ctl(expected_ticks(opts.duration));
        std::size_t jobs = 0;
        bool completed = false;
        // Both queues use the same input schedule and per-inference-job stalls.
        const auto start = Clock::now();
        try {
            run_pipeline(input, [&](const std::atomic<bool>& stop) {
                for (std::uint64_t i = 0; i < target && !stop && !interrupted; ++i) {
                    std::this_thread::sleep_until(start + std::chrono::nanoseconds(i * 1'000'000'000 / 30));
                    if (stop || interrupted) break;
                    input.publish(input.make(mono_ns()));
                }
                if (!stop && !interrupted)
                    std::this_thread::sleep_until(start + std::chrono::seconds(opts.duration));
            }, [&](const Frame& frame) {
                ++jobs;
                std::this_thread::sleep_for(stall && jobs % 3 == 0 ? 78ms : 18ms);
                deliver(ctl, frame);
            });
            completed = true;
        } catch (const std::exception& error) {
            std::cerr << "A/B pipeline: " << error.what() << '\n';
        }
        ctl.finish();
        stats = measure(input, ctl);
        stats.valid = stats.valid && completed;
    } catch (const std::exception& error) {
        std::cerr << "A/B round: " << error.what() << '\n';
    }
    Metrics row;
    row.ages(stats, input.produced);
    row.add("frames_produced", input.produced);
    row.add("frames_processed", stats.processed);
    row.add("overwritten_or_dropped", stats.dropped);
    row.add("in_flight_remaining", stats.remaining);
    row.add("exit_rc", stats.valid && input.produced == target ? 0 : 1);
    return row;
}

void group_stats(std::ostream& out, const std::vector<Metrics>& rounds) {
    auto mean = rounds.front();
    auto worst = rounds.front();
    for (std::size_t i = 0; i < mean.values.size(); ++i) {
        const std::string_view name = mean.values[i].first;
        const bool lower_is_worse = name == "frames_produced" || name == "frames_processed" || name == "tx_frames";
        for (std::size_t round = 1; round < rounds.size(); ++round) {
            const auto value = rounds[round].values[i].second;
            mean.values[i].second += value;
            auto& extreme = worst.values[i].second;
            extreme = lower_is_worse ? std::min(extreme, value) : std::max(extreme, value);
        }
        mean.values[i].second /= rounds.size();
    }
    out << "\"mean\":{";
    mean.json(out);
    out << "},\"worst\":{";
    worst.json(out);
    out << '}';
}

int run_ab(const Options& opts) {
    auto csv = output(opts.out / "latency.csv");
    auto json = output(opts.out / "ab_summary.json");
    json << "{\"duration_s\":" << opts.duration << ",\"rounds_per_group\":" << opts.rounds
         << ",\"stale_rate_denominator\":\"frames_produced\","
            "\"stall_schedule\":\"60 ms extra on every third inference job\",\"groups\":[";
    bool first_group = true;
    int rc = 0;
    std::size_t completed = 0;
    for (bool fifo : {true, false}) {
        for (bool stall : {false, true}) {
            if (interrupted) break;
            const auto policy = fifo ? "fifo4" : "latest";
            const auto load = stall ? "stall60" : "normal";
            if (!first_group) json << ',';
            json << "{\"policy\":\"" << policy << "\",\"load\":\"" << load << "\",\"rounds\":[";
            std::vector<Metrics> rows;
            for (unsigned i = 0; i < opts.rounds && !interrupted; ++i) {
                auto row = run_ab_round(opts, fifo, stall);
                if (first_group && i == 0) {
                    csv << "policy,load,round";
                    row.csv(csv, true);
                }
                csv << policy << ',' << load << ',' << i + 1;
                row.csv(csv, false);
                csv.flush();
                if (i) json << ',';
                json << "{\"round\":" << i + 1 << ',';
                row.json(json);
                json << '}';
                rc |= row.values.back().second != 0;
                ++completed;
                rows.push_back(std::move(row));
            }
            json << ']';
            if (!rows.empty()) {
                json << ',';
                group_stats(json, rows);
            }
            json << '}';
            first_group = false;
        }
    }
    rc |= interrupted != 0;
    json << "],\"exit_rc\":" << rc << "}\n";
    csv.close();
    json.close();
    std::cout << "mode=ab rounds=" << completed << " exit_rc=" << rc << '\n';
    return rc;
}

int run_faults(const Options& opts) {
    auto csv = output(opts.out / "fault.csv");
    auto json = output(opts.out / "fault_summary.json");
    csv << "fault_type,trial,passed,revoke_latency_ms,post_revoke_nonzero,recovered_state\n";
    json << "{\"trials_per_fault\":" << opts.trials
         << ",\"revoke_latency\":\"trigger to first zero packet received by PTY peer\",\"trials\":[";
    std::size_t total = 0, passes = 0, violations = 0;
    for (std::size_t type = 0; type < fault_types.size(); ++type) {
        for (unsigned i = 0; i < opts.trials && !interrupted; ++i) {
            FaultResult result;
            try {
                PtyControl ctl(64, fault_types[type], i % 2 == 0 ? 1 : -1);
                const auto deadline = Clock::now() + 600ms;
                while (!ctl.trial_done && !interrupted && Clock::now() < deadline)
                    std::this_thread::sleep_for(2ms);
                ctl.finish();
                result = ctl.fault_result();
            } catch (const std::exception& error) {
                std::cerr << "fault " << fault_names[type] << ' ' << i + 1 << ": " << error.what() << '\n';
            }
            const auto state = result.observing ? "OBSERVE" : "UNVERIFIED";
            csv << fault_names[type] << ',' << i + 1 << ',' << result.passed << ',';
            if (result.revoke_latency_ms) csv << *result.revoke_latency_ms;
            csv << ',' << result.post_revoke_nonzero << ',' << state << '\n';
            csv.flush();
            if (total++) json << ',';
            json << "{\"fault_type\":\"" << fault_names[type] << "\",\"trial\":" << i + 1
                 << ",\"passed\":" << (result.passed ? "true" : "false") << ",\"revoke_latency_ms\":";
            if (result.revoke_latency_ms) json << *result.revoke_latency_ms;
            else json << "null";
            json << ",\"post_revoke_nonzero\":" << result.post_revoke_nonzero
                 << ",\"recovered_state\":\"" << state << "\"}";
            passes += result.passed;
            violations += result.post_revoke_nonzero;
        }
    }
    const int rc = interrupted || passes != total;
    json << "],\"passed\":" << passes << ",\"total\":" << total
         << ",\"post_revoke_nonzero\":" << violations << ",\"exit_rc\":" << rc << "}\n";
    csv.close();
    json.close();
    std::cout << "mode=faults passed=" << passes << '/' << total << " post_revoke_nonzero="
              << violations << " exit_rc=" << rc << '\n';
    return rc;
}

#if defined(POCKET_HAS_X5_SDK) && POCKET_HAS_X5_SDK
std::size_t fd_count() {
    return std::distance(fs::directory_iterator("/proc/self/fd"), fs::directory_iterator{});
}

void copy_detection(Frame& frame, const media::X5Camera::FrameLease& lease) {
    using namespace inference;
    const auto nv12 = lease.nv12();
    frame.pixels.resize(yolo_frame_bytes);
    auto dest = frame.pixels.begin();
    for (int row = 0; row < yolo_height; ++row) {
        dest = std::copy_n(nv12.y.data + row * nv12.y.stride, yolo_width, dest);
    }
    for (int row = 0; row < yolo_height / 2; ++row) {
        dest = std::copy_n(nv12.uv.data + row * nv12.uv.stride, yolo_width, dest);
    }
}

Metrics run_live_round(const Options& opts, unsigned round) {
    using namespace inference;
    using media::X5Camera;
    const auto before = fd_count();
    FrameInput input(false);
    std::vector<double> bpu_ms;
    Latency stats;
    media::X5FrameStats leases;
    double capture_seconds = 0;
    bool closed = false;
    try {
        X5Camera camera((opts.out / ("lifecycle-round-" + std::to_string(round) + ".csv")).string(),
                        {1280, 720});
        try {
            BpuYoloDetector detector(opts.model);
            tracking::ByteTracker tracker;
            PtyControl ctl(expected_ticks(opts.duration));
            const auto start = mono_ns();
            const auto deadline = start + Stamp{opts.duration} * 1'000'000'000;
            try {
                run_pipeline(input, [&](const std::atomic<bool>& stop) {
                    unsigned consecutive_misses = 0;
                    while (!stop && !interrupted && mono_ns() < deadline) {
                        bool detection_ok = false;
                        {
                            const auto lease = camera.acquire(X5Camera::Stream::detection, 80);
                            detection_ok = static_cast<bool>(lease);
                            if (lease && lease.received_ns() < deadline) {
                                auto frame = input.make(lease.received_ns());
                                copy_detection(*frame, lease);
                                input.publish(std::move(frame));
                            }
                        }
                        const auto preview = camera.acquire(X5Camera::Stream::preview, 80);
                        consecutive_misses = detection_ok && preview ? 0 : consecutive_misses + 1;
                        if (consecutive_misses == 20) throw std::runtime_error("20 incomplete X5 acquisitions");
                    }
                }, [&](const Frame& frame) {
                    const auto result = detector.detect(packed_yolo_frame(frame.pixels.data(), frame.pixels.size()));
                    tracker.update(result.detections, frame.received_ns);
                    bpu_ms.push_back(result.infer_ms);
                    // Each tracker update reaches an observing control tick, including
                    // frames without a target. There is no simulated selection in live mode.
                    deliver(ctl, frame);
                });
            } catch (const std::exception& error) {
                std::cerr << "live pipeline: " << error.what() << '\n';
                ctl.finish();
                capture_seconds = (std::min(mono_ns(), deadline) - start) / 1e9;
                stats = measure(input, ctl);
                stats.valid = false;
                throw;
            }
            ctl.finish();
            capture_seconds = (std::min(mono_ns(), deadline) - start) / 1e9;
            stats = measure(input, ctl);
        } catch (const std::exception& error) {
            std::cerr << "live round " << round << ": " << error.what() << '\n';
            stats.valid = false;
        }
        leases = camera.stats();
        const bool balanced = leases.borrowed == leases.returned && !leases.outstanding && !leases.duplicate_returns;
        closed = camera.close(stats.valid && stats.age.p95 <= 120 && balanced);
    } catch (const std::exception& error) {
        std::cerr << "X5 lifecycle round " << round << ": " << error.what() << '\n';
    }
    const auto after = fd_count();
    const auto bpu = percentiles(bpu_ms);
    const int rc = !closed || before != after || !stats.valid || stats.age.p95 > 120 ||
        bpu_ms.size() != stats.processed;
    Metrics row;
    row.ages(stats, input.produced);
    row.add("capture_frames", input.produced);
    row.add("capture_fps", capture_seconds ? input.produced / capture_seconds : 0);
    row.add("bpu_frames", bpu_ms.size());
    row.add("bpu_fps", capture_seconds ? bpu_ms.size() / capture_seconds : 0);
    row.add("bpu_p50_ms", bpu.p50);
    row.add("bpu_p95_ms", bpu.p95);
    row.add("overwritten_frames", input.dropped());
    row.add("processed_tx", stats.processed);
    row.add("in_flight_remaining", stats.remaining);
    row.add("borrowed", leases.borrowed);
    row.add("returned", leases.returned);
    row.add("outstanding", leases.outstanding);
    row.add("duplicate_returns", leases.duplicate_returns);
    row.add("fd_start", before);
    row.add("fd_end", after);
    row.add("exit_rc", rc);
    return row;
}

int run_live(const Options& opts) {
    auto csv = output(opts.out / "live_latency.csv");
    auto json = output(opts.out / "live_summary.json");
    json << "{\"duration_s\":" << opts.duration << ",\"p95_target_ms\":120,"
            "\"stale_rate_denominator\":\"capture_frames\",\"bpu_time\":\"infer_ms\",\"rounds\":[";
    int rc = 0;
    unsigned completed = 0;
    for (unsigned i = 0; i < opts.rounds && !interrupted; ++i) {
        if (i) std::this_thread::sleep_for(1s);
        if (interrupted) break;
        const auto row = run_live_round(opts, i + 1);
        if (!i) {
            csv << "round";
            row.csv(csv, true);
        }
        csv << i + 1;
        row.csv(csv, false);
        csv.flush();
        if (i) json << ',';
        json << "{\"round\":" << i + 1 << ',';
        row.json(json);
        json << '}';
        rc |= row.values.back().second != 0;
        ++completed;
    }
    rc |= interrupted != 0;
    json << "],\"exit_rc\":" << rc << "}\n";
    csv.close();
    json.close();
    std::cout << "mode=live rounds=" << completed << " exit_rc=" << rc << '\n';
    return rc;
}
#endif

}  // namespace

int main(int argc, char** argv) {
    std::signal(SIGINT, interrupt);
    std::signal(SIGTERM, interrupt);
    try {
        const auto opts = options(argc, argv);
#if !defined(POCKET_HAS_X5_SDK) || !POCKET_HAS_X5_SDK
        if (opts.mode == "live") throw std::invalid_argument("live mode requires POCKET_ENABLE_X5_SDK");
#endif
        fs::create_directories(opts.out);
        if (opts.mode == "ab") return run_ab(opts);
        if (opts.mode == "faults") return run_faults(opts);
#if defined(POCKET_HAS_X5_SDK) && POCKET_HAS_X5_SDK
        return run_live(opts);
#else
        return 1;
#endif
    } catch (const std::exception& error) {
        std::cerr << "pocket_p7b_bench: " << error.what() << '\n';
        return 1;
    }
}
