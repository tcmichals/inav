// SPDX-License-Identifier: GPL-3.0-or-later
// Packet layouts of [SPEC-FLIGHT-17]. The board and the simulator use the same ones.
#pragma once
#include "asp_tlp64.hpp"
#include "inav_port.h"
#include <algorithm>
#include <cmath>
#include <cstring>

namespace pkt {
using abstractx::Tlp64;
enum Tag : uint8_t { kImu = 1, kGps = 2, kMag = 3, kRc = 6, kMotors = 7, kBattery = 8, kHeld = 9 };   // 7 and 8 are proposals
inline constexpr int kRcChannels = 6;
inline constexpr uint64_t kImuPeriodNs = 250'000;  // the E902 sets the chip to 4 kHz; INAV's filters are computed for it
inline constexpr size_t kMotorsArmedAt = 8;        // motor packet: four uint16 throttles, then bit 0 = INAV is armed

inline Tlp64 make(Tag tag) {
    Tlp64 t{};
    t.wire.type = static_cast<uint8_t>(abstractx::TlpType::DmaStream);
    t.wire.channel = static_cast<uint8_t>(abstractx::Channel::Telemetry);
    t.wire.tag = tag;
    return t;
}
inline int16_t be16(const uint8_t* p) { return static_cast<int16_t>((p[0] << 8) | p[1]); }
inline void put_be16(uint8_t* p, int16_t v) { p[0] = static_cast<uint8_t>(static_cast<uint16_t>(v) >> 8); p[1] = static_cast<uint8_t>(v); }
template <class T> T get(const Tlp64& t, size_t at) { T v; std::memcpy(&v, t.wire.payload + at, sizeof v); return v; }
template <class T> void put(Tlp64& t, size_t at, T v) { std::memcpy(t.wire.payload + at, &v, sizeof v); }

inline constexpr uint32_t kGpsLayout = 0x32535047u;                 // "GPS2", first in the packet: speed north and east, not speed and course
inline bool gps_layout_ok(const Tlp64& t) { return get<uint32_t>(t, 0) == kGpsLayout; }
inline port_gps_t parse_gps(const Tlp64& t) {
    port_gps_t g{};
    g.lat_1e7 = get<int32_t>(t, 4);
    g.lon_1e7 = get<int32_t>(t, 8);
    g.alt_cm = get<int32_t>(t, 12) / 10;
    const auto cms = [](double mm) { return static_cast<int16_t>(std::lround(std::clamp(mm * 0.1, -32767.0, 32767.0))); };
    const double north = get<int32_t>(t, 16), east = get<int32_t>(t, 20);
    g.vel_ned_cms[0] = cms(north);
    g.vel_ned_cms[1] = cms(east);
    g.vel_ned_cms[2] = cms(get<int32_t>(t, 28));
    g.ground_speed_cms = cms(std::hypot(north, east));
    const double course = std::atan2(east, north) * 1800.0 / M_PI;
    g.course_decideg = static_cast<uint16_t>(course < 0 ? course + 3600 : course);
    g.sats = t.wire.payload[24];
    g.fix = t.wire.payload[25];
    g.hdop = get<uint16_t>(t, 26);
    g.eph_cm = get<uint16_t>(t, 32);
    g.epv_cm = get<uint16_t>(t, 34);
    return g;
}
}  // namespace pkt
