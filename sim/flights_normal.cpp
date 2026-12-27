// SPDX-License-Identifier: GPL-3.0-or-later
// @verifies [SPEC-IR-03] [SPEC-IR-11] [SPEC-IR-12] [SPEC-IR-21] [SPEC-IR-22] [SPEC-IR-24] [SPEC-IR-25] [SPEC-IR-29] [SPEC-IR-31] [SPEC-IR-32] [SPEC-IR-33] [SPEC-IR-34] [SPEC-IR-35] docs/SPECIFICATION.md
// Flights in which nothing is wrong: every axis, position hold, wind, sticks, return home, other airframes, the battery.
#include "flights.hpp"

namespace sim::fly {
namespace {
// On a stand, turned by hand: INAV's angles follow the real ones.
Task<void> axes() {
    g_world.held = true;
    co_await wait(12);
    near("level: roll", st().roll_deg, 0, 1.5);
    near("level: pitch", st().pitch_deg, 0, 1.5);
    near("facing north: heading", wrap180(st().heading_deg), 0, 4);
    const double q = M_PI / 180;
    g_world.held_rate = {40 * q, 0, 0};  co_await wait(0.5); g_world.held_rate = {}; co_await wait(1);
    near("right side down 20 deg: roll", st().roll_deg, 20, 1.5);
    near("right side down 20 deg: pitch", st().pitch_deg, 0, 1.5);
    g_world.held_rate = {-40 * q, 0, 0}; co_await wait(0.5); g_world.held_rate = {}; co_await wait(1);
    g_world.held_rate = {0, 40 * q, 0};  co_await wait(0.5); g_world.held_rate = {}; co_await wait(1);
    near("nose down 20 deg: pitch", st().pitch_deg, 20, 1.5);
    g_world.held_rate = {0, -40 * q, 0}; co_await wait(0.5); g_world.held_rate = {}; co_await wait(1);
    g_world.held_rate = {0, 0, -90 * q}; co_await wait(1); g_world.held_rate = {}; co_await wait(3);
    near("turned right to east: heading", st().heading_deg, 90, 4);
    g_world.held_rate = {0, 0, -90 * q}; co_await wait(1); g_world.held_rate = {}; co_await wait(3);
    near("turned right to south: heading", st().heading_deg, 180, 4);
}
Task<void> hover() {
    co_await climb_and_hold(5);
    const double h = g_world.pos.z, n = g_world.pos.x, w = g_world.pos.y;
    double drift = 0, dh = 0;
    for (int i = 0; i < 200; ++i) { co_await wait(0.1); drift = std::max(drift, std::hypot(g_world.pos.x - n, g_world.pos.y - w)); dh = std::max(dh, std::fabs(g_world.pos.z - h)); }
    show("20 s later");
    check(drift < 1.5, "20 s position hold: largest drift, m", drift);
    check(dh < 1.5, "20 s position hold: largest height change, m", dh);
    near("INAV's own height agrees, m", st().pos_neu_cm[2] / 100, g_world.pos.z, 1.0);
}
Task<void> wind() {
    co_await climb_and_hold(8);
    const double n = g_world.pos.x, w = g_world.pos.y;
    g_world.wind = {-3, 4, 0};               // 5 m/s
    co_await wait(20);
    show("20 s in 5 m/s wind");
    check(std::hypot(g_world.pos.x - n, g_world.pos.y - w) < 2.5, "position after 20 s of 5 m/s wind, m away", std::hypot(g_world.pos.x - n, g_world.pos.y - w));
}
Task<void> sticks_test() {
    co_await climb_and_hold(10);
    const double e0 = -g_world.pos.y;
    sticks(1700, 1500, 1500, 1500); co_await wait(2);
    check(g_world.roll_deg() > 3, "stick right: right side goes down, deg", g_world.roll_deg());
    check(-g_world.pos.y - e0 > 1, "stick right, facing north: flies east, m", -g_world.pos.y - e0);
    sticks(1500, 1500, 1500, 1500); co_await wait(5);
    const double n0 = g_world.pos.x;
    sticks(1500, 1700, 1500, 1500); co_await wait(2);
    check(g_world.pitch_deg() > 3, "stick forward: nose goes down, deg", g_world.pitch_deg());
    check(g_world.pos.x - n0 > 1, "stick forward, facing north: flies north, m", g_world.pos.x - n0);
    sticks(1500, 1500, 1500, 1500); co_await wait(5);
    const double h0 = g_world.heading_deg();
    sticks(1500, 1500, 1500, 1700); co_await wait(1);
    check(wrap180(g_world.heading_deg() - h0) > 10, "yaw stick right: turns clockwise, deg", wrap180(g_world.heading_deg() - h0));
    sticks(1500, 1500, 1500, 1500); co_await wait(3);
    check(st().armed && g_world.pos.z > 5, "still flying, height m", g_world.pos.z);
}
Task<void> rth() { co_await fly_out(); mode(2000); co_await wait(1); check(st().rth, "return home is on", st().rth); co_await land_at_home("return home by switch"); }
// Another airframe, vibration or wind than INAV is set for. The scenario's name says which.
Task<void> other_aircraft() {
    auto& w = g_world;
    if (g_name == "frame_heavy") w.mass_factor = 1.4;
    if (g_name == "frame_light") w.mass_factor = 0.7;
    if (g_name == "frame_slow_motors") w.lag_factor = 2;
    if (g_name == "frame_more_inertia") w.inertia_factor = 2;
    if (g_name == "frame_less_inertia") w.inertia_factor = 0.5;
    if (g_name.starts_with("vibration")) {
        w.shake_hz = g_name == "vibration_40" ? 40 : g_name == "vibration_60" ? 60 : 180;
        w.shake_gyro = 100; w.shake_acc = 2;
        if (const char* e = std::getenv("INAV_SIM_SHAKE"))   // "Hz deg/s g": to look for the limits
            check(std::sscanf(e, "%lf %lf %lf", &w.shake_hz, &w.shake_gyro, &w.shake_acc) == 3, "INAV_SIM_SHAKE: vibration, Hz", w.shake_hz);
    }
    co_await climb_and_hold(12);
    if (g_name == "gusts") { w.wind = {-3, 4, 0}; w.gust = 2.5; }
    co_await wait(20);                       // INAV learns the throttle for hovering
    check_holds(co_await watch(20), 20, g_name == "gusts" ? 25 : 5, g_name == "gusts" ? 4 : 1.5, 1.5);
}
Task<void> angle_mode() {
    co_await arm();
    g_world.gps_on = false;
    co_await pilot(6, 6, 1500, 1500, 1500);
    check(!st().poshold && !g_world.on_ground, "flying in angle mode without GPS, height m", g_world.pos.z);
    co_await pilot(1, 6, 1700, 1500, 1500); check(g_world.roll_deg() > 5, "stick right: right side down, deg", g_world.roll_deg());
    co_await pilot(1, 6, 1300, 1500, 1500); check(g_world.roll_deg() < -5, "stick left: left side down, deg", g_world.roll_deg());
    co_await pilot(1.5, 6, 1500, 1500, 1500); check(std::fabs(g_world.roll_deg()) < 2, "stick back in the middle: level, deg", g_world.roll_deg());
    co_await pilot(1, 6, 1500, 1700, 1500); check(g_world.pitch_deg() > 5, "stick forward: nose down, deg", g_world.pitch_deg());
    co_await pilot(1, 6, 1500, 1300, 1500); check(g_world.pitch_deg() < -5, "stick back: nose up, deg", g_world.pitch_deg());
    co_await pilot(1.5, 6, 1500, 1500, 1500); check(std::fabs(g_world.pitch_deg()) < 2, "stick back in the middle: level, deg", g_world.pitch_deg());
    double h = g_world.heading_deg();
    co_await pilot(1, 6, 1500, 1500, 1700); check(wrap180(g_world.heading_deg() - h) > 10, "yaw right: clockwise, deg", wrap180(g_world.heading_deg() - h));
    co_await pilot(1, 6, 1500, 1500, 1500);
    h = g_world.heading_deg();
    co_await pilot(1, 6, 1500, 1500, 1300); check(wrap180(g_world.heading_deg() - h) < -10, "yaw left: counter-clockwise, deg", wrap180(g_world.heading_deg() - h));
    mode(1500); co_await pilot(2, 6, 1500, 1500, 1500);
    check(!st().poshold && std::fabs(g_world.roll_deg()) < 5, "position hold asked for without GPS: stays in angle mode, level, deg", g_world.roll_deg());
    mode(1000); co_await pilot(2, 6, 1500, 1500, 1500);
    for (double height = 6; height > -1 && !g_world.on_ground; height -= 0.03) co_await pilot(0.05, height, 1500, 1500, 1500);
    check(g_world.on_ground && g_world.impact_speed < 1.5, "landed by hand, touchdown speed, m/s", g_world.impact_speed);
    sticks(1500, 1500, 1000, 1500); g_world.rc[4] = 1000; co_await wait(0.6);
    check(!st().armed && g_world.command[0] == 0, "switched off after landing", st().armed);
}
// The battery as INAV sees it, until it is nearly empty; and what happens when nothing measures it any more ([SPEC-IR-31]).
Task<void> battery() {
    auto& w = g_world;
    w.weaker = true;
    if (g_name == "battery_comp") check(port_sim_throttle_compensated(), "INAV raises the throttle as the voltage falls", 1);
    w.battery_on = false;
    co_await wait(3);
    check(st().battery == PORT_BATTERY_NONE && st().battery_volt == 0, "nothing measured yet: INAV says no battery, V", st().battery_volt);
    w.battery_on = true;
    co_await climb_and_hold(8);
    near("in a hover: volts, against the real ones", st().battery_volt, w.volt, 0.1);
    near("in a hover: amperes, against the real ones", st().battery_ampere, w.ampere, 1);
    check(st().battery_cells == 4 && st().battery == PORT_BATTERY_OK, "cells counted", st().battery_cells);
    const double real = w.used_mah, seen = st().battery_mah;
    co_await wait(60);
    near("used in 60 s, mAh, against the real use", st().battery_mah - seen, w.used_mah - real, 5);
    std::printf("  the battery goes down\n");
    const double height = w.pos.z;
    double low_at = 0, empty_at = 0, change = 0;
    while (w.charge > 0.02) {
        w.charge -= 0.0005; co_await wait(0.1);              // fast, but slow for INAV's filters
        if (low_at == 0 && st().battery == PORT_BATTERY_LOW) low_at = w.volt / 4;
        if (empty_at == 0 && st().battery == PORT_BATTERY_EMPTY) empty_at = w.volt / 4;
        change = std::max(change, std::fabs(w.pos.z - height));
    }
    near("INAV says low at, V per cell", low_at, 3.5, 0.05);
    near("INAV says empty at, V per cell", empty_at, 3.3, 0.05);
    check(st().armed && change < 1.5, "holds its height all the way down, largest change, m", change);
    w.charge = 0.8; co_await wait(5);
    std::printf("  the converter stops\n");
    const int before = *std::max_element(w.command.begin(), w.command.end());
    w.battery_on = false;
    int highest = 0;
    double away = 0;
    for (int i = 0; i < 1500; ++i) { co_await wait(0.01); highest = std::max<int>(highest, *std::max_element(w.command.begin(), w.command.end())); away = std::max(away, std::fabs(w.pos.z - height)); }
    check(st().battery == PORT_BATTERY_NONE, "INAV says no battery, V", st().battery_volt);
    check(st().armed && away < 1.5, "still at its height, largest change, m", away);
    check(highest < before + 300, "highest motor command", highest);
    w.battery_on = true; co_await wait(5);
    near("measured again, V", st().battery_volt, w.volt, 0.1);
    const uint32_t good = flight::g_count.battery;
    const auto was = st().battery_volt;
    w.alter = [](pkt::Tlp64& t) { if (t.wire.tag == pkt::kBattery) pkt::put<uint16_t>(t, 0, 65535); };
    co_await wait(0.4);
    w.alter = nullptr;
    check(flight::g_count.battery_bad == 8 && flight::g_count.battery == good, "impossible values: refused, times", flight::g_count.battery_bad);
    near("  the last good one stays, V", st().battery_volt, was, 0.1);
}
// The first flight: the converter is not built in yet (owner, 2026-12-27).
Task<void> no_battery() {
    g_world.battery_on = false;
    co_await fly_out();
    check(st().battery == PORT_BATTERY_NONE && flight::g_count.battery == 0, "never a battery reading, V", st().battery_volt);
    mode(2000);
    co_await land_at_home("return home without a battery reading");
}
// INAV looks for a landing only after it has seen a flight: throttle above hover and a turn rate above 7 deg/s (isMulticopterFlying()).
// After a calm flight it lands and leaves the motors on ([SPEC-IR-33]). This shows it, and that the arm switch and one turn help.
Task<void> calm_landing() {
    co_await climb_and_hold(8);
    mode(2000);
    double t = 0;
    while (t < 60 && !g_world.on_ground) { co_await wait(0.5); t += 0.5; }
    co_await wait(20);
    show("20 s after a calm landing");
    check(g_world.on_ground && st().armed, "INAV leaves the motors on, highest command", *std::max_element(g_world.command.begin(), g_world.command.end()));
    g_world.rc[4] = 1000; co_await wait(0.6);
    check(!st().armed && g_world.command[0] == 0, "the arm switch stops them", g_world.command[0]);
    mode(1000); sticks(1500, 1500, 1000, 1500);
    co_await wait(3);
    co_await climb_and_hold(8);
    sticks(1500, 1500, 1500, 1700); co_await wait(2);
    sticks(1500, 1500, 1500, 1500); co_await wait(2);
    mode(2000);
    co_await land_at_home("the same after one turn with the yaw stick");
}

const Flight kFlights[] = {
    {"axes", axes}, {"hover", hover}, {"wind", wind}, {"sticks", sticks_test}, {"rth", rth}, {"angle_mode", angle_mode},
    {"frame_heavy", other_aircraft}, {"frame_light", other_aircraft}, {"frame_slow_motors", other_aircraft}, {"frame_more_inertia", other_aircraft},
    {"frame_less_inertia", other_aircraft}, {"vibration", other_aircraft}, {"vibration_40", other_aircraft}, {"vibration_60", other_aircraft},
    {"gusts", other_aircraft}, {"battery", battery}, {"no_battery", no_battery}, {"calm_landing", calm_landing}, {"battery_comp", battery}
};
}  // namespace

std::span<const Flight> normal_flights() { return kFlights; }
}  // namespace sim::fly
