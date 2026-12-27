// SPDX-License-Identifier: GPL-3.0-or-later
// @impl [SPEC-IR-34] docs/SPECIFICATION.md
// The packets between the E902 and INAV ([SPEC-FLIGHT-17] in the flight repository), written once: for INAV's side, the E902's
// program, the simulator and the tests. Whole numbers only: the E902 has no floating point unit.
#pragma once
#include "asp_tlp64.hpp"
#include <cstring>

namespace pkt {
using abstractx::Tlp64;
enum Tag : uint8_t { kImu = 1, kGps = 2, kMag = 3, kRc = 6, kMotors = 7, kBattery = 8, kHeld = 9 };   // 7 to 9 are proposals
inline constexpr uint32_t kRcChannels = 6, kMotorCount = 4;
inline constexpr uint64_t kImuPeriodNs = 250'000;  // the E902 sets the chip to 4 kHz; INAV's filters are computed for it

inline Tlp64 make(Tag tag, uint64_t stamp_ns = 0) noexcept {
    Tlp64 t{};
    t.wire.type = static_cast<uint8_t>(abstractx::TlpType::DmaStream);
    t.wire.channel = static_cast<uint8_t>(abstractx::Channel::Telemetry);
    t.wire.tag = tag;
    t.wire.timestamp_ns = stamp_ns;
    return t;
}
inline bool is(const Tlp64& t, Tag tag) noexcept { return t.wire.type == static_cast<uint8_t>(abstractx::TlpType::DmaStream) && t.wire.tag == tag; }
inline int16_t be16(const uint8_t* p) noexcept { return static_cast<int16_t>((p[0] << 8) | p[1]); }
inline void put_be16(uint8_t* p, int16_t v) noexcept { p[0] = static_cast<uint8_t>(static_cast<uint16_t>(v) >> 8); p[1] = static_cast<uint8_t>(v); }
template <class T> T get(const Tlp64& t, size_t at) noexcept { T v; std::memcpy(&v, t.wire.payload + at, sizeof v); return v; }
template <class T> void put(Tlp64& t, size_t at, T v) noexcept { std::memcpy(t.wire.payload + at, &v, sizeof v); }

// 1 IMU and 3 compass: as the chip gives them, 16 bits, high byte first. Written by the chip's driver.
inline constexpr size_t kImuAccAt = 2, kImuGyroAt = 8, kMagAt = 0;   // three values each: x, y, z

// 2 GPS. The first word names the layout: "GPS2" has speed north and east, the older one had speed and course there.
struct Gps {
    int32_t lat_1e7, lon_1e7, alt_mm, north_mms, east_mms, down_mms;
    uint16_t hdop_centi, eph_cm, epv_cm;
    uint8_t sats, fix;                      // fix: 0 none, 2 = 2D, 3 = 3D
};
inline constexpr uint32_t kGpsLayout = 0x32535047u;
inline bool gps_layout_ok(const Tlp64& t) noexcept { return get<uint32_t>(t, 0) == kGpsLayout; }
inline void put_gps(Tlp64& t, const Gps& g) noexcept {
    put(t, 0, kGpsLayout);
    put(t, 4, g.lat_1e7);
    put(t, 8, g.lon_1e7);
    put(t, 12, g.alt_mm);
    put(t, 16, g.north_mms);
    put(t, 20, g.east_mms);
    t.wire.payload[24] = g.sats;
    t.wire.payload[25] = g.fix;
    put(t, 26, g.hdop_centi);
    put(t, 28, g.down_mms);
    put(t, 32, g.eph_cm);
    put(t, 34, g.epv_cm);
}
inline Gps get_gps(const Tlp64& t) noexcept {
    return {get<int32_t>(t, 4), get<int32_t>(t, 8), get<int32_t>(t, 12), get<int32_t>(t, 16), get<int32_t>(t, 20), get<int32_t>(t, 28),
            get<uint16_t>(t, 26), get<uint16_t>(t, 32), get<uint16_t>(t, 34), t.wire.payload[24], t.wire.payload[25]};
}

// 6 RC: six channels in microseconds. 7 motors: four DShot values (0 stop, 48 to 2047 run), then whether INAV is armed;
// the time stamp is the one of the IMU sample behind the command. 8 battery: two A/D values in mV. 9: no payload.
inline uint16_t u16(const Tlp64& t, size_t index) noexcept { return get<uint16_t>(t, 2 * index); }
inline void put_u16(Tlp64& t, size_t index, uint16_t v) noexcept { put(t, 2 * index, v); }
inline constexpr size_t kMotorsArmedAt = 2 * kMotorCount;
inline bool armed(const Tlp64& t) noexcept { return (t.wire.payload[kMotorsArmedAt] & 1u) != 0; }
inline Tlp64 make_motors(const uint16_t* dshot, bool is_armed, uint64_t sample_ns) noexcept {
    Tlp64 t = make(kMotors, sample_ns);
    for (size_t i = 0; i < kMotorCount; ++i) put_u16(t, i, dshot[i]);
    t.wire.payload[kMotorsArmedAt] = is_armed;
    return t;
}
}  // namespace pkt
