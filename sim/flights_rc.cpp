// SPDX-License-Identifier: GPL-3.0-or-later
// @verifies [SPEC-IR-03] [SPEC-IR-11] [SPEC-IR-12] [SPEC-IR-21] [SPEC-IR-22] [SPEC-IR-24] [SPEC-IR-25] [SPEC-IR-29] [SPEC-IR-31] [SPEC-IR-32] [SPEC-IR-33] [SPEC-IR-34] [SPEC-IR-35] docs/SPECIFICATION.md
// The pilot's side: lost RC, the arm switch, what INAV must refuse, messages of a ground station.
#include "flights.hpp"

namespace sim::fly {
namespace {
Task<void> rc_loss() {
    co_await fly_out();
    g_world.rc_on = false; co_await wait(2.5);
    check(st().failsafe && st().rth, "RC lost: INAV's failsafe returns home", st().failsafe);
    co_await land_at_home("return home after RC loss");
}
Task<void> rc_loss_short() {
    co_await climb_and_hold(8);
    g_world.rc_on = false; co_await wait(0.3); g_world.rc_on = true; co_await wait(3);
    check(st().armed && !st().failsafe, "0.3 s without RC: keeps flying, no failsafe", st().failsafe);
    check(g_world.pos.z > 5, "height, m", g_world.pos.z);
}
// The pilot's last way out: whatever INAV is doing, the arm switch stops the motors, and they stay off.
Task<void> switched_off() {
    for (const int flying : {1000, 1500, 2000}) {        // angle, position hold, return home
        co_await climb_and_hold(8);
        mode(flying); co_await wait(0.5);
        check(st().armed && !g_world.on_ground && g_world.command[0] >= 48, "flying with this mode switch", flying);
        g_world.rc[4] = 1000;
        double t = 0;
        while (t < 2 && (st().armed || g_world.command[0] || g_world.command[1] || g_world.command[2] || g_world.command[3])) { co_await wait(0.01); t += 0.01; }
        // INAV waits switch_disarm_delay (0.25 s) in case the switch only flickered
        check(t < 0.4, "switched off in flight: all motors commanded to stop after, s", t);
        const uint32_t before = flight::g_count.motor_packets;
        sticks(1500, 1500, 2000, 1500);
        int highest = 0;
        for (int i = 0; i < 300; ++i) { co_await wait(0.01); for (const auto m : g_world.command) highest = std::max(highest, int(m)); }
        check(!st().armed && highest == 0, "throttle full for 3 s: motors stay off, highest command", highest);
        check(flight::g_count.motor_packets > before, "the stop is sent again and again, times", flight::g_count.motor_packets - before);
        check(g_world.on_ground, "it fell down", g_world.pos.z);
        mode(1000); sticks(1500, 1500, 1000, 1500);
        co_await wait(3);
    }
}
Task<void> no_arm() {                        // each reason INAV must refuse
    g_world.gps_on = false;                  // never had a position
    co_await wait(12);
    g_world.rc[4] = 2000; co_await wait(0.5);
    check(!st().armed, "no GPS since start: refused", st().armed);
    refused_for(1u << 11, "INAV names the reason: navigation unsafe");
    g_world.rc[4] = 1000; g_world.gps_on = true; co_await wait(8);
    g_world.rc[2] = 1500; co_await wait(0.2); g_world.rc[4] = 2000; co_await wait(0.5);
    check(!st().armed, "throttle up: refused", st().armed);
    refused_for(1u << 19, "INAV names the reason: throttle");
    g_world.rc[4] = 1000; g_world.rc[2] = 1000; g_world.mag_on = false; co_await wait(5);
    g_world.rc[4] = 2000; co_await wait(0.5);
    check(!st().armed, "no compass: refused", st().armed);
    refused_for((1u << 15) | (1u << 11), "INAV names the reason: hardware or navigation");
    g_world.rc[4] = 1000; g_world.mag_on = true; co_await wait(2);
    port_sim_prepared(false, true, 1370); co_await try_arm(12, "compass never calibrated: refused");
    port_sim_prepared(true, false, 1370); co_await try_arm(13, "accelerometer never calibrated: refused");
    port_sim_prepared(true, true, 1000);  co_await try_arm(26, "INAV's default failsafe_throttle 1000: refused");
    port_sim_prepared(true, true, 1370);
    flight::g_no_realtime = true;        co_await try_arm(26, "INAV_REALTIME not set: refused");
    flight::g_no_realtime = false;
    const double q = M_PI / 180;
    g_world.held = true;
    g_world.held_rate = {60 * q, 0, 0};  co_await wait(1); g_world.held_rate = {};
    co_await try_arm(8, "tilted 60 deg: refused");
    g_world.held_rate = {-60 * q, 0, 0}; co_await wait(1); g_world.held_rate = {}; g_world.held = false;
    g_world.rc_on = false; co_await try_arm(18, "no RC link: refused");
    g_world.rc_on = true; co_await wait(5);
    g_world.rc[4] = 2000; co_await wait(0.5);
    check(st().armed, "everything good again: arms", st().armed);
}
// Messages that INAV itself obeys in flight ([SPEC-IR-12])
Task<void> bad_messages() {
    co_await climb_and_hold(8);
    constexpr int kSimulator = 0x201F, kPassthrough = 245, kStatus = 101;
    const uint8_t take_over[] = {2, 1}, restart[] = {2, 2}, serial[] = {0xFD, 0};
    check(port_sim_message(kStatus, serial, 0), "an ordinary question is answered", 1);
    for (const auto* m : {take_over, restart}) {
        check(!port_sim_message(kSimulator, m, 2), "simulator message in flight: refused", m[1]);
        co_await wait(5);
        check(st().armed && !g_world.on_ground && g_world.pos.z > 5, "still flying 5 s later, height m", g_world.pos.z);
    }
    check(!port_sim_message(kPassthrough, serial, 2), "passthrough in flight: refused", 0);
    check(!port_sim_console(), "INAV's console, asked for just before arming: does not open", 0);
    // Every message number INAV has or could have, with contents of several sizes: nothing may change
    const uint32_t before = port_sim_settings_sum();
    const auto from = g_world.pos;
    double away = 0;
    uint32_t sent = 0, obeyed = 0;
    const struct { int first, last; } ranges[] = {{0, 255}, {0x1000, 0x10FF}, {0x1F00, 0x1FFF}, {0x2000, 0x23FF}, {0x3000, 0x300F}};
    for (int round = 0; round < 3; ++round) for (const auto& r : ranges) for (int what = r.first; what <= r.last; ++what) {
        for (const int size : {0, 1, 2, 5, 9, 24, 60}) {
            uint8_t data[60];
            for (auto& b : data) { (void)g_world.noise(1); b = round == 0 ? uint8_t{0} : static_cast<uint8_t>(g_world.rng >> 20); }
            obeyed += port_sim_message(what, data, size);
            ++sent;
        }
        co_await wait(0.004);
        away = std::max(away, std::hypot(g_world.pos.x - from.x, g_world.pos.y - from.y, g_world.pos.z - from.z));
    }
    check(sent > 30000 && obeyed > 500, "messages of every number sent in flight", sent);
    check(port_sim_settings_sum() == before, "  no setting changed; questions answered", obeyed);
    check(st().armed && !st().failsafe && !st().rth && away < 1.5, "  it stayed where it was, m", away);
    g_world.rc[4] = 1000; co_await wait(1);
    const uint8_t arm_switch[] = {0, 0, 0, 0, 1};
    check(!st().armed && port_sim_message(35, arm_switch, 5) && port_sim_settings_sum() != before, "disarmed, a setting can be changed", port_sim_settings_sum() != before);
}
// The receiver has lost the transmitter and goes on sending the last stick positions: a flight program can not tell that from a pilot who
// holds still. This shows what happens, so that the receiver gets set up to stop instead ([SPEC-IR-32]).
Task<void> rc_repeated() {
    co_await climb_and_hold(8);
    const auto from = g_world.pos;
    sticks(1500, 1700, 1500, 1500);                          // the transmitter goes silent while the stick is forward
    co_await wait(20);
    const double way = std::hypot(g_world.pos.x - from.x, g_world.pos.y - from.y);
    show("20 s of old sticks");
    check(!st().failsafe && !st().rth, "INAV does not notice: no failsafe", st().failsafe);
    check(way > 30, "it flies on, m", way);
    g_world.rc_on = false; co_await wait(3);                 // a receiver that stops sending
    check(st().failsafe && st().rth, "the receiver stops sending: INAV returns home", st().failsafe);
    co_await land_at_home("home after that");
}
// RC is lost and comes back with the arm switch off. INAV ignores the switch until a stick is moved; the owner keeps that ([SPEC-IR-21]).
Task<void> switch_in_failsafe() {
    for (const bool landed : {false, true}) {
        std::printf(landed ? "  after a landing by failsafe that INAV did not notice\n" : "  in the air\n");
        co_await climb_and_hold(8);
        g_world.rc_on = false; co_await wait(3);
        check(st().failsafe && st().armed, "RC lost: failsafe", st().failsafe);
        double t = 0;
        while (landed && t < 60 && !g_world.on_ground) { co_await wait(0.5); t += 0.5; }
        g_world.rc[4] = 1000; sticks(1500, 1500, 1500, 1500);
        g_world.rc_on = true; co_await wait(5);
        check(st().armed && g_world.command[0] != 0, "RC back, switch off, sticks centred: motors stay on, command", g_world.command[0]);
        sticks(1600, 1500, 1000, 1500); co_await wait(1);
        check(!st().armed && g_world.command[0] == 0, "a stick moved: the switch stops them within 1 s", g_world.command[0]);
        if (landed) co_return;
        while (!g_world.on_ground) co_await wait(0.1);
        mode(1000); sticks(1500, 1500, 1000, 1500); co_await wait(8);
    }
}
// RC lost high up, set to land where it is: INAV's default would stop the motors after 20 s, still in the air.
Task<void> high_landing() {
    port_sim_lands_in_failsafe();
    co_await climb_and_hold(60);
    g_world.rc_on = false;
    double t = 0, off_at = -1;
    for (; t < 150 && !g_world.on_ground; t += 0.1) { co_await wait(0.1); if (g_world.command[0] == 0 && off_at < 0) off_at = g_world.pos.z; }
    check(g_world.on_ground && t > 20, "down after, s", t);
    check(off_at < 0.5, "motors stopped at height, m (-1: not before the ground)", off_at);
    check(g_world.impact_speed < 4, "touchdown speed, m/s", g_world.impact_speed);
}
// A ground station writes another loop time while disarmed. The control steps and filters keep the old one: no arming before a restart.
Task<void> looptime_changed() {
    co_await wait(11);
    constexpr int kSetLoopTime = 74;
    for (const int us : {0, 250, 4000}) {
        const uint8_t v[2] = {uint8_t(us), uint8_t(us >> 8)};
        check(port_sim_message(kSetLoopTime, v, 2), "MSP_SET_LOOP_TIME while disarmed: obeyed, us", us);
        co_await try_arm(26, "  refused to arm");
    }
    const uint8_t v[2] = {uint8_t(500 & 0xFF), uint8_t(500 >> 8)};
    check(port_sim_message(kSetLoopTime, v, 2), "set back to 500", 500);
    co_await climb_and_hold(8);
    check(st().armed, "the value of the start again: arms and flies", st().armed);
}
// The ground station runs the motors for a test and INAV starts again: the stop has to reach the motors, not only INAV's own variables.
Task<void> stop_motors() {
    co_await wait(11);
    constexpr int kSetMotor = 214;
    uint8_t v[16]{};
    for (int i = 0; i < 8; ++i) { v[2 * i] = uint8_t(1200 & 0xFF); v[2 * i + 1] = uint8_t(1200 >> 8); }
    check(port_sim_message(kSetMotor, v, sizeof v), "MSP_SET_MOTOR while disarmed: obeyed", 1200);
    co_await wait(0.1);
    check(!st().armed && g_world.command[0] >= 48, "the motors run for the test", g_world.command[0]);
    port_sim_stop_motors();                             // as in fcReboot(); no control step runs meanwhile
    int highest = 0;
    for (const auto m : g_world.command) highest = std::max(highest, int(m));
    check(highest == 0, "INAV's stopMotors(): highest command", highest);
}

const Flight kFlights[] = {
    {"rc_loss", rc_loss}, {"rc_loss_short", rc_loss_short}, {"switched_off", switched_off}, {"no_arm", no_arm}, {"bad_messages", bad_messages},
    {"looptime_changed", looptime_changed}, {"stop_motors", stop_motors}, {"rc_repeated", rc_repeated}, {"high_landing", high_landing}, {"switch_in_failsafe", switch_in_failsafe}
};
}  // namespace

std::span<const Flight> rc_flights() { return kFlights; }
}  // namespace sim::fly
