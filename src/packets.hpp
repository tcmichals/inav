// SPDX-License-Identifier: GPL-3.0-or-later
// A GPS packet as INAV wants it. The layouts themselves are in board/packet_layout.hpp.
#pragma once
#include "packet_layout.hpp"
#include "inav_port.h"
#include <algorithm>
#include <cmath>

namespace pkt {
inline port_gps_t parse_gps(const Tlp64& t) {
    port_gps_t g{};
    const Gps w = get_gps(t);
    g.lat_1e7 = w.lat_1e7;
    g.lon_1e7 = w.lon_1e7;
    g.alt_cm = w.alt_mm / 10;
    const auto cms = [](double mm) { return static_cast<int16_t>(std::lround(std::clamp(mm * 0.1, -32767.0, 32767.0))); };
    const double north = w.north_mms, east = w.east_mms;
    g.vel_ned_cms[0] = cms(north);
    g.vel_ned_cms[1] = cms(east);
    g.vel_ned_cms[2] = cms(w.down_mms);
    g.ground_speed_cms = cms(std::hypot(north, east));
    const double course = std::atan2(east, north) * 1800.0 / M_PI;
    g.course_decideg = static_cast<uint16_t>(course < 0 ? course + 3600 : course);
    g.sats = w.sats;
    g.fix = w.fix;
    g.hdop = w.hdop_centi;
    g.eph_cm = w.eph_cm;
    g.epv_cm = w.epv_cm;
    return g;
}
}  // namespace pkt
