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
    bool gps_repeat = false; pkt::Tlp64 last_gps{};   // fault: the last solution again and again
    int gps_fix = 3;
    bool imu_repeat = false, imu_stuck = false;   // faults: the same packet again; new packets with old values
    void (*alter)(pkt::Tlp64&) = nullptr;     // fault: changes a packet on its way; false data that looks right
    double shake_hz = 0, shake_gyro = 0, shake_acc = 0;   // vibration that reaches the IMU: deg/s and g
    double gust = 0;                          // m/s rms, changing over about a second
    double mass_factor = 1, inertia_factor = 1, lag_factor = 1, thrust_factor = 1;   // another airframe than the one INAV is set for
    uint16_t imu_sequence = 0;
    pkt::Tlp64 last_imu{};
    bool imu_on = true, mag_on = true, gps_on = true, rc_on = true, battery_on = true;
    int packet_behind_imu = 0;                // fault of the E902, after every IMU sample: 1 a packet with a tag nobody knows, 2 one of another type
    uint32_t imu_keep_every = 0;              // fault: a chip at a lower rate; 80 is 50 Hz
    uint32_t imu_delay_us = 0;                // the next IMU packet arrives this much later; its time stamp stays
    double imu_clock = 1;                     // fault: the chip samples at another rate; 0.5 looks like 8 kHz
    std::array<uint16_t, 6> rc{1500, 1500, 1000, 1500, 1000, 1000};   // A E T R arm mode
    // battery: 4 cells, 5 Ah, 20 mOhm
    double charge = 1;                        // 1 full, 0 empty
    bool weaker = false;                      // the motors give less thrust as the voltage falls
    double ampere = 0, volt = 16.8, used_mah = 0;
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
    Vec gust_now;
};
extern World g_world;
}  // namespace sim
