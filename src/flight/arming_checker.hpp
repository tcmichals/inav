/*
 * Copyright (C) 2026 Tim Michals
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * `tcmichals/inav` - Pre-Arming Safety Checker & Hardware Validation Engine
 */

#ifndef ARMING_CHECKER_HPP
#define ARMING_CHECKER_HPP

#include <cmath>
#include <cstdint>

namespace abstractx::flight {

enum class ArmingPreventReason : uint32_t {
    None              = 0,
    NoImu             = (1 << 0), // IMU sensor not responding
    NoBaro            = (1 << 1), // Baro sensor missing
    NoGpsFix          = (1 << 2), // 3D GPS fix required for RTH
    ThrottleNotZero   = (1 << 3), // Stick throttle above minimum
    SystemCalibrating = (1 << 4), // Gyro calibration in progress
    BatteryCritical   = (1 << 5), // Battery voltage below 3.3V/cell
    AngleTilted       = (1 << 6), // Quadcopter tilted > 25 degrees on ground
    NoRcLink          = (1 << 7), // no fresh RC frame
    ArmSwitchOn       = (1 << 8)  // the switch is on but arming was refused: it has to go off first
};

// The same state as INAV's armingFlags (fc/runtime_config.h), which the Configurator shows.
[[nodiscard]] constexpr uint32_t inav_arming_flags(uint32_t reasons, bool armed) noexcept {
    if (armed) return 1u << 2;                                   // ARMED
    uint32_t flags = 0;
    const auto map = [&](ArmingPreventReason r, unsigned bit) {
        if ((reasons & static_cast<uint32_t>(r)) != 0u) flags |= 1u << bit;
    };
    map(ArmingPreventReason::AngleTilted, 8);                    // NOT_LEVEL
    map(ArmingPreventReason::SystemCalibrating, 9);              // SENSORS_CALIBRATING
    map(ArmingPreventReason::NoGpsFix, 11);                      // NAVIGATION_UNSAFE
    map(ArmingPreventReason::ArmSwitchOn, 14);                   // ARM_SWITCH
    map(ArmingPreventReason::NoImu, 15);                         // HARDWARE_FAILURE
    map(ArmingPreventReason::NoBaro, 15);
    map(ArmingPreventReason::BatteryCritical, 15);
    map(ArmingPreventReason::NoRcLink, 18);                      // RC_LINK
    map(ArmingPreventReason::ThrottleNotZero, 19);               // THROTTLE
    return flags;
}

class ArmingChecker {
public:
    constexpr ArmingChecker() noexcept = default;

    static uint32_t evaluate_arming_flags(
        bool imu_ok,
        bool baro_ok,
        bool baro_required,
        bool gps_3d_fix,
        bool gps_required,
        uint16_t throttle_us,
        bool calibrating,
        float cell_voltage_v,
        bool battery_required,
        float roll_deg,
        float pitch_deg
    ) noexcept {
        uint32_t flags = 0;

        if (!imu_ok) flags |= static_cast<uint32_t>(ArmingPreventReason::NoImu);
        if (baro_required && !baro_ok) flags |= static_cast<uint32_t>(ArmingPreventReason::NoBaro);
        if (gps_required && !gps_3d_fix) flags |= static_cast<uint32_t>(ArmingPreventReason::NoGpsFix);
        if (throttle_us > 1100) flags |= static_cast<uint32_t>(ArmingPreventReason::ThrottleNotZero);
        if (calibrating) flags |= static_cast<uint32_t>(ArmingPreventReason::SystemCalibrating);
        if (battery_required && cell_voltage_v < 3.3f) flags |= static_cast<uint32_t>(ArmingPreventReason::BatteryCritical);
        if (std::abs(roll_deg) > 25.0f || std::abs(pitch_deg) > 25.0f) {
            flags |= static_cast<uint32_t>(ArmingPreventReason::AngleTilted);
        }

        return flags;
    }
};

// Arm switch state. A high switch alone never arms:
//   - the switch must have been seen low while disarmed, then go high (a transition, so a switch
//     that is high at power-up, or still high after a disarm, does nothing)
//   - at that transition the RC must be fresh and prevent_flags (evaluate_arming_flags) must be 0;
//     a refused transition is used up: the switch has to go low and high again
//   - with stale RC nothing arms, and an armed vehicle stays armed (ending the flight then is the
//     failsafe's decision, through disarm())
//   - a low switch with fresh RC disarms
class ArmSwitch {
public:
    static constexpr uint16_t kSwitchOnUs = 1700;

    constexpr ArmSwitch() noexcept = default;

    [[nodiscard]] constexpr bool update(uint16_t switch_us, bool rc_fresh, uint32_t prevent_flags) noexcept {
        const bool switch_on = switch_us > kSwitchOnUs;
        if (!rc_fresh) {
            if (!armed_) seen_low_ = false;
            return armed_;
        }
        if (armed_) {
            if (!switch_on) {
                armed_ = false;
                seen_low_ = true;
            }
            return armed_;
        }
        if (!switch_on) {
            seen_low_ = true;
            return false;
        }
        if (seen_low_) {
            seen_low_ = false;
            armed_ = (prevent_flags == 0u);
        }
        return armed_;
    }

    constexpr void disarm() noexcept {
        armed_ = false;
        seen_low_ = false;
    }

    [[nodiscard]] constexpr bool armed() const noexcept { return armed_; }

private:
    bool armed_{false};
    bool seen_low_{false};
};

} // namespace abstractx::flight

#endif // ARMING_CHECKER_HPP
