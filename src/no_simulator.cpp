// SPDX-License-Identifier: GPL-3.0-or-later
// @impl [SPEC-IR-14] docs/SPECIFICATION.md: the aircraft's program has no simulator in it; the environment can not start one
#include "inav_port.h"
extern "C" {
bool sim_enabled(void) { return false; }
bool sim_on_flight_thread(void) { return false; }
uint64_t sim_now_us(void) { return 0; }
void sim_sleep_us(uint64_t) {}
void sim_settings_hook(void) {}
}
bool sim_spawn_scenario() { return false; }
