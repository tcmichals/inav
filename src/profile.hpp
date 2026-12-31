// SPDX-License-Identifier: GPL-3.0-or-later
// INAV in AbstractX's profiler ([SPEC-IR-05]): INAV_TRACE=<file> or INAV_TRACE=udp:<ip:port> turns it on.
#pragma once
#include "link_counts.hpp"
#include "abstractx/abstractx.hpp"
#include "abstractx/trace/event_trace.hpp"
#include "abstractx/trace/runtime_stats.hpp"

namespace profile {
inline constexpr uint32_t kTask = 0xA0000000u;           // + INAV task number
inline constexpr uint32_t kImuToMotor = 0xB0000001u;     // IMU packet taken from the queue to motor command
inline constexpr uint8_t kBlackboxStream = 64;           // AbstractX uses the low stream numbers itself
inline constexpr uint8_t kLinkStream = 65;               // links::Report behind its mark ([SPEC-IR-39])
abstractx::Config config();                              // for abstractx::init()
void started();                                          // after abstractx::init()
bool finish();                                           // before the program ends; false: a part of the recording is lost
void link_report(const links::Report& r);                    // both ends of the links, into the recording
inline bool on() { return abstractx::events::g_events.timeline_on; }
inline uint64_t now() { return abstractx::stats::now_cycles(); }
inline void span(uint32_t id, uint64_t start) {
    if (on()) abstractx::events::span(abstractx::events::kResume, id, start, now() - start);
}
}  // namespace profile
