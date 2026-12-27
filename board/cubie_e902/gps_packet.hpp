// SPDX-License-Identifier: GPL-3.0-or-later
// @impl [SPEC-IR-34] docs/SPECIFICATION.md
// The GPS solution as a packet ([SPEC-FLIGHT-17] tag 2), in whole numbers: the E902 has no floating point unit, and its library would take 8 KB.
#pragma once
#include "asp_tlp64.hpp"
#include "gps_types.hpp"
#include <cstring>

namespace board {
inline constexpr uint32_t kGpsLayout = 0x32535047u;   // "GPS2": the layout with speed north and east. The older one had speed and course there.

inline abstractx::Tlp64 gps_packet(const abstractx::drivers::gps::GpsSample& s) noexcept {
    using abstractx::drivers::gps::GpsFixType;
    abstractx::Tlp64 t{};
    t.wire.type = static_cast<uint8_t>(abstractx::TlpType::DmaStream);
    t.wire.channel = static_cast<uint8_t>(abstractx::Channel::Telemetry);
    t.wire.tag = 2;
    t.wire.timestamp_ns = s.timestamp_ns;
    const auto put = [&t](size_t at, auto v) { std::memcpy(t.wire.payload + at, &v, sizeof v); };
    put(0, kGpsLayout);
    put(4, static_cast<int32_t>(s.latitude_1e7));
    put(8, static_cast<int32_t>(s.longitude_1e7));
    put(12, static_cast<int32_t>(s.altitude_cm * 10));
    put(16, static_cast<int32_t>(s.vel_n_cms * 10));
    put(20, static_cast<int32_t>(s.vel_e_cms * 10));
    t.wire.payload[24] = s.num_sats;
    t.wire.payload[25] = s.fix_type == GpsFixType::Fix3D ? 3u : s.fix_type == GpsFixType::Fix2D ? 2u : 0u;
    put(26, static_cast<uint16_t>(s.hdop_centi));
    put(28, static_cast<int32_t>(s.vel_d_cms * 10));
    put(32, static_cast<uint16_t>(s.eph_cm));
    put(34, static_cast<uint16_t>(s.epv_cm));
    return t;
}
}  // namespace board
