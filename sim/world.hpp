// SPDX-License-Identifier: GPL-3.0-or-later
// A small quadcopter and its sensors. World axes: x north, y west, z up. Body axes: x forward, y left, z up.
// The physics is written from the movement of the aircraft, not from INAV's code.
#pragma once
#include "packets.hpp"
#include <array>
#include <cstdint>

namespace sim {
struct Vec { double x{}, y{}, z{}; };
struct World {
    // state
    Vec pos, vel, omega;                      // omega in body axes, rad/s
    std::array<double, 9> R{1, 0, 0, 0, 1, 0, 0, 0, 1};   // body to world
    std::array<double, 4> thrust{};           // N, motor 1 rear right, 2 front right, 3 rear left, 4 front left
    std::array<uint16_t, 4> command{};        // DShot
    uint64_t last_command_us = 0;
    // what the test controls
    bool held = false;                        // on a stand: turns with held_rate, does not move
    Vec held_rate;
    Vec wind;                                 // world, m/s
    int imu_drop_every = 0; uint32_t imu_dropped = 0;   // fault: every n-th IMU packet is lost on the way
    bool imu_repeat = false, imu_stuck = false;   // faults: the same packet again; new packets with old values
    uint16_t imu_sequence = 0;
    pkt::Tlp64 last_imu{};
    bool imu_on = true, mag_on = true, gps_on = true, rc_on = true;
    std::array<uint16_t, 6> rc{1500, 1500, 1000, 1500, 1000, 1000};   // A E T R arm mode
    // results
    double max_height = 0, impact_speed = 0;
    bool on_ground = true;

    double roll_deg() const;                  // + right side down
    double pitch_deg() const;                 // + nose down
    double heading_deg() const;               // clockwise from north
    double distance() const;
    void step(double dt, uint64_t now_us);    // physics
    void send_due_packets(uint64_t now_us);   // sensors
    double noise(double rms);
    uint64_t rng = 0x9E3779B97F4A7C15ull;
    Vec accel;                                // world
};
extern World g_world;
}  // namespace sim
