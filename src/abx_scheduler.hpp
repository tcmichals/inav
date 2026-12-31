// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "abstractx/abstractx.hpp"
#include "link_counts.hpp"
#include "packets.hpp"

namespace flight {
inline constexpr uint32_t kRxDepth = 64;
inline abstractx::coro::AsyncQueue<abstractx::Tlp64, kRxDepth> g_rx;   // packets for INAV
using MotorSink = void (*)(const abstractx::Tlp64&);
inline MotorSink g_motor_sink = nullptr;
struct Counters { uint32_t imu, mag, gps, rc, unknown, motor_packets, no_imu_disarms, imu_old, imu_missed, gps_false, battery, battery_bad, held_disarms;
                  uint32_t motors_given; };   // every packet given to the motor link, stops too: the number the E902 checks ([SPEC-IR-39])
inline Counters g_count{};
inline links::Compare g_links;                              // both ends of the links to the E902
inline int g_command_low = 9999, g_command_high = 0;   // range of the motor commands, for the tests
inline bool g_no_realtime = false;                     // the flight thread has no priority of its own: no arming ([SPEC-IR-17])
}  // namespace flight
