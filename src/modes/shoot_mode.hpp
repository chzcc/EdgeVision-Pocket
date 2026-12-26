#pragma once

#include <cstdint>
#include <optional>

namespace pocket::modes {

enum class ShootMode { Lock, PanFollow, SubjectTrack };
enum class SpeedProfile { Slow, Standard, Fast };
enum class FirmwareModeAck { Unknown, Lock, PanFollow, SubjectTrack };

struct SpeedLimits {
    std::int16_t max_rate_ddeg_s;
    std::int16_t max_accel_ddeg_s2;
};

class ModeManager {
public:
    std::uint64_t request_mode(ShootMode target);
    bool confirm_firmware_mode(std::uint64_t mode_epoch, FirmwareModeAck ack);
    bool allow_visual_outer_loop() const;
    bool outer_loop_controls_roll() const { return false; }
    SpeedLimits set_speed_profile(SpeedProfile profile);

private:
    std::uint64_t mode_epoch_{};
    bool pending_confirm_{};
    ShootMode target_{ShootMode::Lock};
    std::optional<ShootMode> active_mode_;
    SpeedLimits limits_{20, 150};
};

}  // namespace pocket::modes
