#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>

namespace pocket::xf {

using Request = std::array<std::uint8_t, 40>;
using Reply = std::array<std::uint8_t, 26>;

// XF(A5) V1.0.4. Preserve packed flags and camera words as wire values.
struct Tx {
    std::uint8_t cmd{};
    std::uint8_t aux{};
    std::array<std::uint8_t, 3> ctrl{};  // roll, pitch, yaw
    std::array<std::int16_t, 3> value{};
    std::uint8_t uav_flags{};
    std::array<std::int16_t, 6> uav{};
    std::array<std::uint32_t, 3> camera{};
};

struct Rx {
    std::uint8_t fw{};
    std::uint8_t hw{};
    std::uint8_t inv{};
    std::uint8_t mode{};
    std::uint8_t temp_ready{};
    std::uint8_t cmd_status{};
    std::uint8_t cmd_value{};
    // Note 27: rate (pitch, roll, yaw) in 0.1 deg/s.
    // Attitude (roll, pitch, yaw) and joint (pitch, roll, yaw) are in 0.01 deg.
    std::array<std::int16_t, 9> data{};
};

Request encode(const Tx& tx);
std::optional<Tx> decode_tx(const Request& frame);
std::optional<Rx> decode_rx(const Reply& frame);

class Parser {
public:
    std::optional<Rx> push(std::uint8_t byte);
    std::size_t crc_errors() const { return errors_; }
    void reset();  // discard incomplete input and clear the error count

private:
    Reply buffer_{};
    std::size_t used_{};
    std::size_t errors_{};
};

}  // namespace pocket::xf
