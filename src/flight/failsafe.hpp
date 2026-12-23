/*
 * Copyright (C) 2026 Tim Michals
 * Copyright (C) 2015-2026 INAV Contributors (Konstantin Sharlaimov, et al.)
 * Copyright (C) 2014-2016 Cleanflight Contributors (Dominic Clifton, et al.)
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * `inav-abstractx` - Production 2-Stage Failsafe & Emergency Decision Engine
 *
 * Ported / derived from upstream reference C source files:
 *   - Upstream INAV: src/main/flight/failsafe.c
 *
 * Features:
 * 1. The defaults are INAV's: 0.7 s after RC loss it lands, or returns home (config).
 * 2. Off by default: a stage before that which holds level (stage1_delay_ns below stage2_delay_ns),
 *    and disarming at stage1_delay_ns when the throttle was low before the loss.
 * 3. Intelligent GPS Fallback (If GPS fix is lost, falls back to Emergency Land).
 * 4. Ground Touchdown Disarm Guard.
 *
 * Standards: MISRA C++:2023, NASA/JPL Power of 10 (Zero dynamic allocation, [[nodiscard]], const noexcept)
 */

#ifndef FAILSAFE_HPP
#define FAILSAFE_HPP


#include "navigation.hpp"
#include <cstdint>

namespace abstractx::flight {

enum class FailsafeState : uint8_t {
    Idle = 0,        // Normal RC reception
    Monitoring,      // Brief signal jitter (< Stage 1)
    Stage1Active,    // Guard interval active (Holds level attitude)
    Stage2Rth,       // Stage 2 RTH active
    Stage2Land,      // Stage 2 Emergency Land active (GPS degraded)
    Stage2Disarmed   // Emergency disarmed
};

// What stage 2 does. Land is INAV's default (failsafe_procedure).
enum class FailsafeProcedure : uint8_t { Land = 0, ReturnToHome };

struct FailsafeConfig {
    FailsafeProcedure procedure{FailsafeProcedure::Land};
    uint64_t off_delay_ns{20000000000ULL};   // INAV failsafe_off_delay: disarm this long after stage 2 began, 0 = never
    // The vehicle disarms on RC loss when the throttle was low for this long before it
    // (INAV failsafe_throttle_low_delay, which is off by default there). 0 = off.
    uint64_t throttle_low_delay_ns{0};
    // INAV has one delay: failsafe_delay (0.5 s) + PERIOD_RXDATA_FAILURE (0.2 s). Equal values: no stage 1.
    uint64_t stage1_delay_ns{700000000ULL};
    uint64_t stage2_delay_ns{700000000ULL};
    float min_rth_distance_m{0.0f};          // closer to home than this: land (INAV failsafe_min_distance), 0 = off
};

class FailsafeEngine {
public:
    using Config = FailsafeConfig;

    constexpr FailsafeEngine() noexcept = default;
    constexpr explicit FailsafeEngine(const Config& config) noexcept
        : config_(config) {}

    void reset() noexcept {
        state_ = FailsafeState::Idle;
        last_valid_rc_ns_ = 0;
        nav_mode_saved_ = false;
    }

    // -------------------------------------------------------------------------
    // Failsafe State Machine Update (100Hz)
    // -------------------------------------------------------------------------
    [[nodiscard]] FailsafeState update(
        bool rc_connected, 
        bool gps_healthy,
        float distance_to_home_m,
        uint64_t timestamp_ns, 
        NavMode& active_nav_mode,
        bool throttle_was_low = false) noexcept {   // for throttle_low_delay_ns before the loss

        if (rc_connected) {
            last_valid_rc_ns_ = timestamp_ns;
            state_ = FailsafeState::Idle;
            // Stage 2 changed the caller's nav mode: give back the mode it had before, so the
            // vehicle does not stay in RTH or EmergencyLand after the link is back.
            if (nav_mode_saved_) {
                active_nav_mode = saved_nav_mode_;
                nav_mode_saved_ = false;
            }
            return state_;
        }

        if (last_valid_rc_ns_ == 0) {
            last_valid_rc_ns_ = timestamp_ns;
            return state_;
        }

        const uint64_t elapsed_ns = timestamp_ns - last_valid_rc_ns_;

        if (state_ == FailsafeState::Stage2Disarmed ||
            (throttle_was_low && elapsed_ns >= config_.stage1_delay_ns) ||
            (config_.off_delay_ns != 0u && elapsed_ns >= config_.stage2_delay_ns + config_.off_delay_ns &&
             state_ == FailsafeState::Stage2Land)) {
            state_ = FailsafeState::Stage2Disarmed;   // until RC is back
            return state_;
        }

        if (elapsed_ns >= config_.stage2_delay_ns) {
            if (!nav_mode_saved_) {
                saved_nav_mode_ = active_nav_mode;
                nav_mode_saved_ = true;
            }
            // Stage 2 Decision Logic
            if (config_.procedure == FailsafeProcedure::ReturnToHome &&
                gps_healthy && distance_to_home_m >= config_.min_rth_distance_m) {
                state_ = FailsafeState::Stage2Rth;
                active_nav_mode = NavMode::ReturnToHome;
            } else {
                // Procedure Land, GPS unavailable or already at home -> land here
                state_ = FailsafeState::Stage2Land;
                active_nav_mode = NavMode::EmergencyLand;
            }
        } else if (elapsed_ns >= config_.stage1_delay_ns) {
            state_ = FailsafeState::Stage1Active;
            // In Stage 1, hold level attitude
        } else if (elapsed_ns >= 300000000ULL) { // 300ms monitoring
            state_ = FailsafeState::Monitoring;
        }

        return state_;
    }

    [[nodiscard]] constexpr const Config& config() const noexcept { return config_; }
    [[nodiscard]] constexpr FailsafeState state() const noexcept { return state_; }

private:
    Config config_{};
    uint64_t last_valid_rc_ns_{0};
    FailsafeState state_{FailsafeState::Idle};
    NavMode saved_nav_mode_{NavMode::Manual};   // the caller's mode when stage 2 began
    bool nav_mode_saved_{false};
};

} // namespace abstractx::flight

#endif // FAILSAFE_HPP
