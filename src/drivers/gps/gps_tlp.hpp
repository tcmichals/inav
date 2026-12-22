/*
 * Copyright (C) 2026 Tim Michals
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * `tcmichals/inav` - The GPS sample as a telemetry packet (tag 2): one place writes and reads it.
 */

#ifndef GPS_TLP_HPP
#define GPS_TLP_HPP

#include "gps_types.hpp"
#include "asp_tlp64.hpp"
#include <algorithm>
#include <cmath>
#include <cstring>

namespace abstractx::drivers::gps {

inline constexpr uint8_t kGpsSampleTag = 2u;

// Payload, little-endian: 0 iTOW, 4 lat 1e-7 deg, 8 lon 1e-7 deg, 12 height mm, 16 ground speed mm/s,
// 20 course 1e-5 deg, 24 satellites, 25 fix (UBX numbering: 2 = 2D, 3 = 3D), 26 HDOP 0.01,
// 28 speed down mm/s, 32 horizontal and 34 vertical accuracy in cm (0 = not reported).
[[nodiscard]] inline Tlp64 gps_to_tlp(const GpsSample& s) noexcept {
    Tlp64 t{};
    t.wire.type = static_cast<uint8_t>(TlpType::DmaStream);
    t.wire.channel = static_cast<uint8_t>(Channel::Telemetry);
    t.wire.tag = kGpsSampleTag;
    const float n = static_cast<float>(s.vel_n_cms);
    const float e = static_cast<float>(s.vel_e_cms);
    float course = std::atan2(e, n) * 57.29577951308232f;
    if (course < 0.0f) course += 360.0f;
    const int32_t f[6] = {0, s.latitude_1e7, s.longitude_1e7, s.altitude_cm * 10,
                          static_cast<int32_t>(std::lround(std::sqrt(n * n + e * e) * 10.0f)),
                          static_cast<int32_t>(std::lround(course * 1.0e5f))};
    std::memcpy(t.wire.payload, f, sizeof(f));
    t.wire.payload[24] = s.num_sats;
    t.wire.payload[25] = s.fix_type == GpsFixType::Fix3D ? 3u : (s.fix_type == GpsFixType::Fix2D ? 2u : 0u);
    std::memcpy(t.wire.payload + 26, &s.hdop_centi, 2);
    const int32_t vel_d = static_cast<int32_t>(s.vel_d_cms) * 10;
    std::memcpy(t.wire.payload + 28, &vel_d, 4);
    std::memcpy(t.wire.payload + 32, &s.eph_cm, 2);
    std::memcpy(t.wire.payload + 34, &s.epv_cm, 2);
    return t;
}

[[nodiscard]] inline GpsSample gps_from_tlp(const Tlp64& t) noexcept {
    int32_t f[6];
    std::memcpy(f, t.wire.payload, sizeof(f));
    int32_t vel_d = 0;
    uint16_t hdop = 0, eph = 0, epv = 0;
    std::memcpy(&hdop, t.wire.payload + 26, 2);
    std::memcpy(&vel_d, t.wire.payload + 28, 4);
    std::memcpy(&eph, t.wire.payload + 32, 2);
    std::memcpy(&epv, t.wire.payload + 34, 2);
    const auto cms = [](float v) { return static_cast<int16_t>(std::clamp(v, -32767.0f, 32767.0f)); };

    GpsSample s{};
    s.latitude_1e7 = f[1];
    s.longitude_1e7 = f[2];
    s.altitude_cm = f[3] / 10;
    // Ground speed along the course over ground: North = speed * cos(course), East = speed * sin(course)
    const float course_rad = static_cast<float>(f[5]) * (1.0e-5f * 0.017453292519943295f);
    const float speed_cms = static_cast<float>(f[4]) * 0.1f;
    s.vel_n_cms = cms(speed_cms * std::cos(course_rad));
    s.vel_e_cms = cms(speed_cms * std::sin(course_rad));
    s.vel_d_cms = cms(static_cast<float>(vel_d) * 0.1f);
    s.ground_course_decideg = static_cast<uint16_t>(f[5] / 10000);
    s.num_sats = t.wire.payload[24];
    if (hdop != 0u) s.hdop_centi = hdop;
    if (eph != 0u) s.eph_cm = eph;
    if (epv != 0u) s.epv_cm = epv;
    s.fix_type = t.wire.payload[25] == 3u ? GpsFixType::Fix3D
               : (t.wire.payload[25] == 2u ? GpsFixType::Fix2D : GpsFixType::NoFix);
    s.valid = s.fix_type == GpsFixType::Fix3D;   // INAV sets GPS_FIX only for a 3D fix
    s.timestamp_ns = t.wire.timestamp_ns;
    return s;
}

} // namespace abstractx::drivers::gps

#endif // GPS_TLP_HPP
