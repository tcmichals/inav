// SPDX-License-Identifier: GPL-3.0-or-later
// What every simulated flight uses: the checks, the sticks, arming, and the list each group of flights gives.
#pragma once
#include "abx_scheduler.hpp"
#include "board.hpp"
#include "profile.hpp"
#include "world.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <span>
#include <string>

void sim_stall_us(uint64_t us);

namespace sim::fly {
using abstractx::coro::Task;
using sim::g_world;

extern int g_failed;
extern bool g_queue_overflows;            // the flight makes the queue overflow on purpose
extern const std::string g_name;          // INAV_SIM: the flight's name

port_status_t st();
double wrap180(double d);
void check(bool ok, const char* what, double value);
void near(const char* what, double value, double want, double tol);
inline auto wait(double s) { return abstractx::hal::get_timer_driver().sleep_us_async(static_cast<uint32_t>(s * 1e6)); }
void show(const char* when);
void mode(int us);                        // 1000 angle, 1500 position hold, 2000 return home
void sticks(int a, int e, int t, int r);
Task<void> arm();
Task<void> climb_and_hold(double height);
Task<void> fly_out();
Task<void> land_at_home(const char* what);
void refused_for(uint32_t reasons, const char* what);   // bits of fc/runtime_config.h
uint32_t lost_on_links(const links::Report& r);         // on every link together; more than sent counts too ([SPEC-IR-39])
Task<void> try_arm(int bit, const char* what);
struct Seen { double seconds = 0, tilt = 0, away = 0, height_change = 0; };
Task<Seen> watch(double seconds);         // until the time is over, or the flight is
void check_holds(const Seen& s, double seconds, double tilt, double away, double height);
Task<void> pilot(double seconds, double height, int a, int e, int r);

struct Flight { const char* name; Task<void> (*fn)(); };
std::span<const Flight> normal_flights();   // flights_normal.cpp
std::span<const Flight> rc_flights();       // flights_rc.cpp
std::span<const Flight> sensor_flights();   // flights_sensors.cpp
std::span<const Flight> link_flights();     // flights_link.cpp
}  // namespace sim::fly
