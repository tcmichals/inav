// SPDX-License-Identifier: GPL-3.0-or-later
// The flight thread's own core, priority and locked memory ([SPEC-IR-17]): INAV_REALTIME=<core>:<priority>
#pragma once
#include <cstdint>

namespace realtime {
void start_or_exit();        // for the calling thread; nothing without INAV_REALTIME
void stop();                 // back to an ordinary thread, before the program starts itself again
uint64_t other_cores();      // all but the flight thread's, one bit each; 0: no core is set aside
}  // namespace realtime
