// SPDX-License-Identifier: GPL-3.0-or-later
// The flight thread's own core, priority and locked memory ([SPEC-IR-17]): INAV_REALTIME=<core>:<priority>
#pragma once
#include <cstdint>

namespace realtime {
bool start_or_exit();        // for the calling thread; false without INAV_REALTIME: nothing changed
void stop();                 // back to an ordinary thread, before the program starts itself again
uint64_t other_cores();      // all but the flight thread's, one bit each; 0: no core is set aside
}  // namespace realtime
