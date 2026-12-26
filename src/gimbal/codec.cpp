#include "codec.hpp"

#include <cstring>

namespace pocket::xf {
namespace {

constexpr std::uint8_t tx0 = 0xa9, tx1 = 0x5b;
constexpr std::uint8_t rx0 = 0xb5, rx1 = 0x9a;

// CRC-16/XMODEM: init 0, polynomial 0x1021, unreflected, no final XOR.
template <std::size_t N>
std::uint16_t checksum(const std::array<std::uint8_t, N>& frame) {
    std::uint16_t crc = 0;
    for (std::size_t i = 0; i < N - 2; ++i) {
        crc ^= static_cast<std::uint16_t>(frame[i] << 8);
        for (int bit = 0; bit < 8; ++bit) {
            crc = static_cast<std::uint16_t>((crc << 1) ^ ((crc & 0x8000) ? 0x1021 : 0));
        }
    }
    return crc;
}

template <std::size_t N>
bool crc_ok(const std::array<std::uint8_t, N>& frame) {
    return checksum(frame) == ((frame[N - 2] << 8) | frame[N - 1]);
}

void put_i16(std::uint8_t* dst, std::int16_t value) {
    const auto raw = static_cast<std::uint16_t>(value);
    dst[0] = static_cast<std::uint8_t>(raw);
    dst[1] = static_cast<std::uint8_t>(raw >> 8);
}

std::int16_t get_i16(const std::uint8_t* src) {
    const int raw = src[0] | (src[1] << 8);
    return static_cast<std::int16_t>(raw < 32768 ? raw : raw - 65536);
}

}  // namespace

Request encode(const Tx& tx) {
    Request frame{tx0, tx1, tx.cmd, tx.aux};
    for (std::size_t i = 0; i < tx.ctrl.size(); ++i) {
        frame[4 + 3 * i] = tx.ctrl[i];
        put_i16(frame.data() + 5 + 3 * i, tx.value[i]);
    }
    frame[13] = tx.uav_flags;
    for (std::size_t i = 0; i < tx.uav.size(); ++i) {
        put_i16(frame.data() + 14 + 2 * i, tx.uav[i]);
    }
    for (std::size_t i = 0; i < tx.camera.size(); ++i) {
        for (std::size_t j = 0; j < 4; ++j) {
            frame[26 + 4 * i + j] = static_cast<std::uint8_t>(tx.camera[i] >> (8 * j));
        }
    }
    const auto crc = checksum(frame);
    frame[38] = static_cast<std::uint8_t>(crc >> 8);
    frame[39] = static_cast<std::uint8_t>(crc);
    return frame;
}

std::optional<Tx> decode_tx(const Request& frame) {
    if (frame[0] != tx0 || frame[1] != tx1 || !crc_ok(frame)) return std::nullopt;
    Tx tx{};
    tx.cmd = frame[2];
    tx.aux = frame[3];
    for (std::size_t i = 0; i < tx.ctrl.size(); ++i) {
        tx.ctrl[i] = frame[4 + 3 * i];
        tx.value[i] = get_i16(frame.data() + 5 + 3 * i);
    }
    tx.uav_flags = frame[13];
    for (std::size_t i = 0; i < tx.uav.size(); ++i) {
        tx.uav[i] = get_i16(frame.data() + 14 + 2 * i);
    }
    for (std::size_t i = 0; i < tx.camera.size(); ++i) {
        for (std::size_t j = 0; j < 4; ++j) {
            tx.camera[i] |= std::uint32_t{frame[26 + 4 * i + j]} << (8 * j);
        }
    }
    return tx;
}

std::optional<Rx> decode_rx(const Reply& frame) {
    if (frame[0] != rx0 || frame[1] != rx1 || !crc_ok(frame)) return std::nullopt;
    Rx rx{};
    rx.fw = frame[2];
    rx.hw = frame[3];
    rx.inv = frame[4] & 1;
    rx.mode = (frame[4] >> 1) & 7;
    rx.temp_ready = (frame[4] >> 4) & 1;
    rx.cmd_status = frame[5] & 7;
    rx.cmd_value = frame[5] >> 3;
    for (std::size_t i = 0; i < rx.data.size(); ++i) {
        rx.data[i] = get_i16(frame.data() + 6 + 2 * i);
    }
    return rx;
}

std::optional<Rx> Parser::push(std::uint8_t byte) {
    if (used_ == 0 && byte != rx0) return std::nullopt;
    if (used_ == 1 && byte != rx1) {
        used_ = byte == rx0 ? 1 : 0;  // B5 B5 9A starts at the second B5.
        return std::nullopt;
    }
    buffer_[used_++] = byte;
    if (used_ < buffer_.size()) return std::nullopt;
    if (auto reply = decode_rx(buffer_)) {
        used_ = 0;
        return reply;
    }
    ++errors_;
    // A truncated frame may have consumed part of the next reply. Keep the
    // earliest possible header, including a lone B5 at the end of the buffer.
    used_ = 0;
    for (std::size_t i = 1; i < buffer_.size(); ++i) {
        if (buffer_[i] == rx0 && (i + 1 == buffer_.size() || buffer_[i + 1] == rx1)) {
            used_ = buffer_.size() - i;
            std::memmove(buffer_.data(), buffer_.data() + i, used_);
            break;
        }
    }
    return std::nullopt;
}

void Parser::reset() {
    used_ = 0;
    errors_ = 0;
}

}  // namespace pocket::xf
