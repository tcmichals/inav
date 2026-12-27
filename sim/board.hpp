// SPDX-License-Identifier: GPL-3.0-or-later
// The simulated aircraft's board: the E902's program (its real bridge and the real shared memory) and the FPGA's registers.
#pragma once
#include "packets.hpp"
#include "board_link.hpp"

namespace sim::board {
bool on();                                 // INAV_SIM_BOARD
bool start();                              // connects INAV to it
void from_sensor(pkt::Tlp64 t);            // a sensor's packet at the E902
void turn(uint64_t now_us);                // the E902's program and the FPGA
void restart_e902(uint64_t off_us);        // faults
void restart_fpga(uint64_t off_us);
void unplug_fpga(uint64_t off_us);         // it keeps its power
uint32_t enabled();                        // times the motor outputs were switched on
uint32_t old_commands();
uint32_t worst_us();                       // IMU sample to motor command at the E902
}  // namespace sim::board
