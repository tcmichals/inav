/*
 * Copyright (C) 2026 Tim Michals
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * `tcmichals/inav` - RC channels from the FPGA's PWM decoder, as a telemetry TLP ([SPEC-SITL-05]).
 *
 * Tag 6, payload 6 x uint16 little-endian pulse width in us: roll, pitch, throttle, yaw, arm, mode.
 * Whoever reads the decoder sends one only while every channel has a good pulse: no packets means no RC.
 */

#ifndef RC_TLP_HPP
#define RC_TLP_HPP

#include "asp_tlp64.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>

namespace abstractx::drivers::rc {

inline constexpr uint8_t kRcSampleTag = 6;
inline constexpr size_t kRcTlpChannels = 6;
inline constexpr uint16_t kRcPulseLowUs = 750, kRcPulseHighUs = 2250;   // INAV's PWM_PULSE_MIN / PWM_PULSE_MAX

// Takes the packet whole or not at all: one bad pulse and `channels` keeps its old values.
[[nodiscard]] inline bool rc_from_tlp(const Tlp64& tlp, std::array<uint16_t, 16>& channels) noexcept {
    std::array<uint16_t, kRcTlpChannels> us{};
    for (size_t i = 0; i < us.size(); ++i) {
        us[i] = static_cast<uint16_t>(tlp.wire.payload[i * 2] | (tlp.wire.payload[i * 2 + 1] << 8));
        if (us[i] < kRcPulseLowUs || us[i] > kRcPulseHighUs) return false;
    }
    for (size_t i = 0; i < us.size(); ++i) channels[i] = std::clamp<uint16_t>(us[i], 1000, 2000);
    return true;
}

[[nodiscard]] inline Tlp64 rc_to_tlp(const std::array<uint16_t, kRcTlpChannels>& us) noexcept {
    Tlp64 t{};
    t.wire.type = static_cast<uint8_t>(TlpType::DmaStream);
    t.wire.channel = static_cast<uint8_t>(Channel::Telemetry);
    t.wire.tag = kRcSampleTag;
    for (size_t i = 0; i < us.size(); ++i) {
        t.wire.payload[i * 2] = static_cast<uint8_t>(us[i] & 0xFFu);
        t.wire.payload[i * 2 + 1] = static_cast<uint8_t>(us[i] >> 8);
    }
    return t;
}

} // namespace abstractx::drivers::rc

#endif // RC_TLP_HPP
