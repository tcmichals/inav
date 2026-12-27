// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "abstractx/shm_tlp_ring.hpp"
#include <cstdint>

namespace board_link {
void start_or_exit();                                                     // INAV_LINK; call after abstractx::init()
bool start(int event_fd, abstractx::shm::Window& window, uint32_t look_us);   // the simulator's memory; look_us: look this often, do not sleep
bool on();
struct Counters { uint32_t taken, lost, restarts, motors_not_sent; };
Counters counters();
}  // namespace board_link
