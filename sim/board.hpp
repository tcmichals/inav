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
// Faults on the links ([SPEC-IR-39]), each for the next n packets
void lose_to_linux(pkt::Kind kind, int n);     // counted by the E902, never in the shared memory
void damage_to_linux(pkt::Kind kind, int n);   // one bit changed in the shared memory
void lose_from_linux(int n);                   // a motor command vanishes on its way to the E902
void damage_from_linux(int n);                 // one bit of the newest packet changed before the E902 reads it
void damage_to_fpga(int n);                    // a motor command: the FPGA refuses it and says so. A model; the real link is in test/board/bridge_fpga.cpp
void damage_from_fpga(int n);                  // an answer with a wrong checksum: the E902's link drops it
uint32_t enabled();                        // times the motor outputs were switched on
uint32_t old_commands();
uint32_t worst_us();                       // IMU sample to motor command at the E902
}  // namespace sim::board
