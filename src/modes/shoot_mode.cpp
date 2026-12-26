#include "modes/shoot_mode.hpp"

#include <stdexcept>

namespace pocket::modes {

std::uint64_t ModeManager::request_mode(ShootMode target) {
    target_ = target;
    active_mode_.reset();
    pending_confirm_ = true;
    return ++mode_epoch_;
}

bool ModeManager::confirm_firmware_mode(std::uint64_t mode_epoch, FirmwareModeAck ack) {
    if (!pending_confirm_ || mode_epoch != mode_epoch_) return false;
    const bool matches =
        (target_ == ShootMode::Lock && ack == FirmwareModeAck::Lock) ||
        (target_ == ShootMode::PanFollow && ack == FirmwareModeAck::PanFollow) ||
        (target_ == ShootMode::SubjectTrack && ack == FirmwareModeAck::SubjectTrack);
    if (!matches) return false;
    active_mode_ = target_;
    pending_confirm_ = false;
    return true;
}

bool ModeManager::allow_visual_outer_loop() const {
    return !pending_confirm_ && active_mode_ == ShootMode::SubjectTrack;
}

SpeedLimits ModeManager::set_speed_profile(SpeedProfile profile) {
    switch (profile) {
        case SpeedProfile::Slow: limits_ = {10, 100}; break;
        case SpeedProfile::Standard: limits_ = {20, 150}; break;
        case SpeedProfile::Fast: limits_ = {30, 200}; break;
        default: throw std::invalid_argument("unknown speed profile");
    }
    return limits_;
}

}  // namespace pocket::modes
