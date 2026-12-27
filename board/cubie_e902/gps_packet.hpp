// SPDX-License-Identifier: GPL-3.0-or-later
// @impl [SPEC-IR-34] docs/SPECIFICATION.md
// The GPS solution as a packet, in whole numbers: the E902 has no floating point unit, and its library would take 8 KB.
#pragma once
#include "gps_types.hpp"
#include "packet_layout.hpp"

namespace board {
inline abstractx::Tlp64 gps_packet(const abstractx::drivers::gps::GpsSample& s) noexcept {
    using abstractx::drivers::gps::GpsFixType;
    abstractx::Tlp64 t = pkt::make(pkt::kGps, s.timestamp_ns);
    pkt::put_gps(t, {static_cast<int32_t>(s.latitude_1e7), static_cast<int32_t>(s.longitude_1e7), static_cast<int32_t>(s.altitude_cm * 10),
                     static_cast<int32_t>(s.vel_n_cms * 10), static_cast<int32_t>(s.vel_e_cms * 10), static_cast<int32_t>(s.vel_d_cms * 10),
                     static_cast<uint16_t>(s.hdop_centi), static_cast<uint16_t>(s.eph_cm), static_cast<uint16_t>(s.epv_cm), s.num_sats,
                     static_cast<uint8_t>(s.fix_type == GpsFixType::Fix3D ? 3u : s.fix_type == GpsFixType::Fix2D ? 2u : 0u)});
    return t;
}
}  // namespace board
