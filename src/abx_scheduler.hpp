// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "abstractx/abstractx.hpp"
#include "packets.hpp"

namespace flight {
inline abstractx::coro::AsyncQueue<abstractx::Tlp64, 64> g_rx;   // packets for INAV
using MotorSink = void (*)(const abstractx::Tlp64&);
inline MotorSink g_motor_sink = nullptr;
struct Counters { uint32_t imu, mag, gps, rc, unknown, motor_packets, no_imu_disarms; };
inline Counters g_count{};
}  // namespace flight
