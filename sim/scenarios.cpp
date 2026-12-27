// SPDX-License-Identifier: GPL-3.0-or-later
// @verifies [SPEC-IR-03] [SPEC-IR-11] [SPEC-IR-12] [SPEC-IR-21] [SPEC-IR-22] [SPEC-IR-24] [SPEC-IR-25] [SPEC-IR-29] [SPEC-IR-31] [SPEC-IR-32] [SPEC-IR-33] [SPEC-IR-34] [SPEC-IR-35] docs/SPECIFICATION.md
// Flights with a pass or fail result. INAV_SIM names the scenario. Expected values come from the movement of the aircraft.
#include "profile.hpp"
#include "abx_scheduler.hpp"
#include "world.hpp"
#include "board.hpp"
#include <algorithm>
#include <cstdio>
#include "gyro_filters.h"
#include <cstdlib>
#include <string>

using abstractx::coro::Task;
using sim::g_world;
void sim_run_packets();
void sim_stall_us(uint64_t us);

namespace {
int g_failed = 0;
bool g_queue_overflows = false;           // the test makes the queue overflow on purpose
const std::string g_name = std::getenv("INAV_SIM") ? std::getenv("INAV_SIM") : "";
port_status_t st() { port_status_t s; port_status(&s); return s; }
double wrap180(double d) { while (d > 180) d -= 360; while (d < -180) d += 360; return d; }

void check(bool ok, const char* what, double value) {
    std::printf("  %s %-62s %9.2f\n", ok ? "ok  " : "FAIL", what, value);
    if (!ok) ++g_failed;
}
void near(const char* what, double value, double want, double tol) { check(std::fabs(value - want) <= tol, what, value); }
auto wait(double s) { return abstractx::hal::get_timer_driver().sleep_us_async(static_cast<uint32_t>(s * 1e6)); }
void show(const char* when) {
    const auto s = st();
    std::printf("[%7.2f s] %-22s height %6.2f  north %7.2f  east %7.2f  roll %6.1f pitch %6.1f heading %5.1f  armed %d flags %08x\n", sim_now_us() * 1e-6, when,
                g_world.pos.z, g_world.pos.x, -g_world.pos.y, g_world.roll_deg(), g_world.pitch_deg(), g_world.heading_deg(), s.armed, s.arming_flags);
}
void mode(int us) { g_world.rc[5] = static_cast<uint16_t>(us); }     // 1000 angle, 1500 position hold, 2000 return home
void sticks(int a, int e, int t, int r) { g_world.rc[0] = uint16_t(a); g_world.rc[1] = uint16_t(e); g_world.rc[2] = uint16_t(t); g_world.rc[3] = uint16_t(r); }

Task<void> arm() {
    co_await wait(12);                       // gyro zero, GPS
    show("before arming");
    check(!st().armed && g_world.command[0] == 0, "motors stopped while disarmed", g_world.command[0]);
    g_world.rc[4] = 2000;
    co_await wait(0.5);
    show("armed");
    check(st().armed, "INAV armed (value: INAV's arming flags)", st().arming_flags);
}
Task<void> climb_and_hold(double height) {
    co_await arm();
    sticks(1500, 1500, 1600, 1500);
    for (int i = 0; i < 400 && g_world.pos.z < height; ++i) co_await wait(0.05);
    sticks(1500, 1500, 1500, 1500);
    co_await wait(0.5);                      // INAV takes the throttle stick at switch-on as "hold this height"
    mode(1500);
    co_await wait(8);
    show("position hold");
    check(st().poshold, "position hold is on", st().poshold);
    check(!g_world.on_ground && g_world.pos.z > height - 2, "really flying, height m", g_world.pos.z);
}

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
Task<void> fly_out() {
    co_await climb_and_hold(12);
    sticks(1700, 1850, 1500, 1600); co_await wait(3);   // away, and turned
    sticks(1600, 1850, 1500, 1500); co_await wait(8);
    sticks(1500, 1500, 1500, 1500); co_await wait(3);
    show("away from home");
    check(g_world.distance() > 20, "distance from home before the test, m", g_world.distance());
}
Task<void> land_at_home(const char* what) {
    double limit = 0;
    while (limit < 180 && st().armed) { co_await wait(0.5); limit += 0.5; }
    show("end");
    std::printf("  %s\n", what);
    check(g_world.distance() < 4, "landed this far from home, m", g_world.distance());
    check(g_world.on_ground, "on the ground", g_world.pos.z);
    check(!st().armed, "INAV disarmed after landing", st().armed);
    check(g_world.impact_speed < 1.5, "touchdown speed, m/s", g_world.impact_speed);
}
Task<void> rth() { co_await fly_out(); mode(2000); co_await wait(1); check(st().rth, "return home is on", st().rth); co_await land_at_home("return home by switch"); }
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
Task<void> imu_loss() {
    co_await climb_and_hold(5);
    g_world.imu_on = false;
    const uint32_t before = flight::g_count.motor_packets;
    co_await wait(0.02);
    check(flight::g_count.motor_packets - before <= 1, "IMU lost: motor commands sent after that", flight::g_count.motor_packets - before);
    co_await wait(0.23);
    check(!st().armed, "IMU lost for 0.25 s: disarmed", st().armed);
    g_world.imu_on = true; co_await wait(1);
    check(!st().armed && g_world.command[0] == 0, "IMU back: motors stay off", g_world.command[0]);
}
// The link repeats its last packet, or the chip's values freeze: that is not a measurement.
Task<void> imu_frozen() {
    co_await climb_and_hold(8);
    g_world.imu_repeat = true; co_await wait(0.25);
    check(!st().armed, "same IMU packet for 0.25 s: disarmed", st().armed);
    g_world.imu_repeat = false;
}
Task<void> imu_stuck() {
    co_await climb_and_hold(8);
    g_world.imu_stuck = true; co_await wait(0.3);
    check(!st().armed, "IMU values stand still for 0.3 s: disarmed", st().armed);
    g_world.imu_stuck = false;
}
// Every 50th IMU packet gets lost between E902 and INAV: counted exactly, and the aircraft holds its place.
Task<void> imu_dropped() {
    co_await climb_and_hold(8);
    check(flight::g_count.imu_missed == 0, "nothing lost before: missing packets", flight::g_count.imu_missed);
    const double height = g_world.pos.z;
    g_world.imu_drop_every = 50; co_await wait(5); g_world.imu_drop_every = 0; co_await wait(0.1);
    check(g_world.imu_dropped > 300, "IMU packets thrown away", g_world.imu_dropped);
    check(flight::g_count.imu_missed == g_world.imu_dropped, "INAV's side counts the same", flight::g_count.imu_missed);
    check(st().armed && std::fabs(g_world.roll_deg()) < 5 && std::fabs(g_world.pos.z - height) < 1, "still holding, height m", g_world.pos.z);
}
// Linux holds the flight thread. Afterwards the packets that waited must not make the control loop jump.
Task<void> stall() {
    co_await climb_and_hold(8);
    for (int ms : {2, 5, 10, 15}) {
        co_await wait(2);
        const uint32_t before = flight::g_count.motor_packets;
        flight::g_command_low = 9999; flight::g_command_high = 0;
        co_await wait(0.1);
        const int normal = flight::g_command_high - flight::g_command_low;
        flight::g_command_low = 9999; flight::g_command_high = 0;
        sim_stall_us(uint64_t(ms) * 1000);
        co_await wait(0.02);
        const int after = flight::g_command_high - flight::g_command_low;
        std::printf("  stall %2d ms: motor commands spread over %d DShot steps, %d before; %u steps\n", ms, after, normal, flight::g_count.motor_packets - before);
        check(after < 3 * normal + 60, "motor commands after the stall stay near the ones before", after);
        check(st().armed && std::fabs(g_world.roll_deg()) < 5 && std::fabs(g_world.pitch_deg()) < 5, "still level, deg", g_world.roll_deg());
    }
}
// Known packets with impossible contents
Task<void> bad_values() {
    co_await climb_and_hold(8);
    const auto good = g_world.rc;
    for (auto& c : g_world.rc) c = 0;
    co_await wait(3);
    check(st().failsafe, "RC channels all 0 us: failsafe", st().failsafe);
    check(st().armed && g_world.pos.z > 2, "still flying, height m", g_world.pos.z);
    g_world.rc = good; co_await wait(3);
    for (auto& c : g_world.rc) c = 65535;
    co_await wait(3);
    check(st().failsafe, "RC channels all 65535 us: failsafe", st().failsafe);
}
Task<void> mag_loss() {
    co_await climb_and_hold(8);
    check(st().mag_ok, "compass good before", st().mag_ok);
    g_world.mag_on = false; co_await wait(0.5);
    check(!st().mag_ok, "compass lost: INAV says unhealthy", st().mag_ok);
    co_await wait(10);
    show("10 s without compass");
    check(g_world.pos.z > 5 && st().armed, "still flying 10 s later, height m", g_world.pos.z);
}
Task<void> gps_loss() {
    co_await climb_and_hold(8);
    g_world.gps_on = false; co_await wait(3);
    show("3 s without GPS");
    check(!st().gps_fix, "GPS lost: INAV drops the fix", st().gps_fix);
    mode(1000); co_await wait(1);
    check(std::fabs(g_world.roll_deg()) < 5 && std::fabs(g_world.pitch_deg()) < 5, "angle mode still level, deg", g_world.roll_deg());
}
Task<void> gps_and_rc_loss() {
    co_await climb_and_hold(8);
    g_world.gps_on = false; co_await wait(4);
    g_world.rc_on = false;
    double t = 0;
    while (t < 120 && !g_world.on_ground) { co_await wait(0.5); t += 0.5; }
    show("GPS and RC lost");
    check(g_world.on_ground, "came down after, s", t);
    // Without GPS and barometer nothing measures height: INAV integrates the accelerometer and falls faster than it
    // thinks (3.4 m/s here, 2026-12-26). This limit records that; it does not call it a soft landing.
    check(g_world.impact_speed < 4, "touchdown speed, m/s (hard: no height sensor left)", g_world.impact_speed);
}
void refused_for(uint32_t reasons, const char* what) { check((st().arming_flags & reasons) != 0, what, st().arming_flags); }   // fc/runtime_config.h
Task<void> try_arm(int bit, const char* what) {
    co_await wait(1);
    g_world.rc[4] = 2000; co_await wait(0.5);
    check(!st().armed && g_world.command[0] == 0, what, st().armed);
    refused_for(1u << bit, "  INAV names the reason");
    g_world.rc[4] = 1000; co_await wait(0.5);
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
Task<void> bad_packets() {
    co_await climb_and_hold(5);
    for (int i = 0; i < 200; ++i) {
        pkt::Tlp64 t = pkt::make(static_cast<pkt::Tag>(10 + i % 40));
        for (auto& b : t.wire.payload) b = 0x7F;
        (void)flight::g_rx.try_push(t);
        co_await wait(0.01);
    }
    check(flight::g_count.unknown == 200, "unknown packets counted and dropped", flight::g_count.unknown);
    check(st().armed && std::fabs(g_world.roll_deg()) < 5 && g_world.pos.z > 3, "still flying level, height m", g_world.pos.z);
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
struct Seen { double seconds = 0, tilt = 0, away = 0, height_change = 0; };
Task<Seen> watch(double seconds) {           // until the time is over, or the flight is
    const auto from = g_world.pos;
    Seen s;
    for (; s.seconds < seconds && st().armed && !g_world.on_ground; s.seconds += 0.02) {
        co_await wait(0.02);
        s.tilt = std::max({s.tilt, std::fabs(g_world.roll_deg()), std::fabs(g_world.pitch_deg())});
        s.away = std::max(s.away, std::hypot(g_world.pos.x - from.x, g_world.pos.y - from.y));
        s.height_change = std::max(s.height_change, std::fabs(g_world.pos.z - from.z));
    }
    co_return s;
}
void check_holds(const Seen& s, double seconds, double tilt, double away, double height) {
    check(s.seconds >= seconds - 0.1, "  flew on, s", s.seconds);
    check(s.tilt < tilt, "  largest tilt, deg", s.tilt);
    check(s.away < away, "  largest way from its place, m", s.away);
    check(s.height_change < height, "  largest height change, m", s.height_change);
}
// Data that looks right and is not. Every nth packet of a kind gets random contents, as after a damage that no checksum caught.
template <uint8_t kTag, int kEvery> void damage(pkt::Tlp64& t) {
    static int n = 0;
    if (t.wire.tag != kTag || ++n % kEvery != 0) return;
    const uint32_t layout = pkt::get<uint32_t>(t, 0);
    for (auto& b : t.wire.payload) { (void)g_world.noise(1); b = static_cast<uint8_t>(g_world.rng >> 20); }
    if (kTag == pkt::kGps) pkt::put(t, 0, layout);         // the values are the test, not the mark
}
Task<void> damaged_packets() {
    co_await climb_and_hold(12);
    struct Item { const char* what; void (*alter)(pkt::Tlp64&); double tilt, away; };
    for (const Item& i : {Item{"every 8th GPS packet damaged", damage<pkt::kGps, 8>, 5, 2}, Item{"every 5th compass packet damaged", damage<pkt::kMag, 5>, 5, 2},
                          Item{"every 25th RC packet damaged", damage<pkt::kRc, 25>, 5, 2}, Item{"every 400th IMU packet damaged", damage<pkt::kImu, 400>, 5, 2}}) {
        std::printf("  %s\n", i.what);
        g_world.alter = i.alter;
        check_holds(co_await watch(15), 15, i.tilt, i.away, 3);
        g_world.alter = nullptr;
        co_await wait(3);
    }
}
// The aircraft has no barometer: a false GPS must not take it along ([SPEC-IR-29]). Each fault stays for 20 s and then goes away again.
sim::Vec g_false;                                 // m north, west, up
double g_creep = 0;                          // m/s north
Task<void> gps_jump() {
    co_await climb_and_hold(12);
    g_world.alter = [](pkt::Tlp64& t) {
        if (t.wire.tag != pkt::kGps) return;
        g_false.x += g_creep * 0.125;
        pkt::put<int32_t>(t, 4, pkt::get<int32_t>(t, 4) + int32_t(g_false.x / 0.0111319));
        pkt::put<int32_t>(t, 8, pkt::get<int32_t>(t, 8) - int32_t(g_false.y / 0.0111319 / 0.677));
        pkt::put<int32_t>(t, 12, pkt::get<int32_t>(t, 12) + int32_t(g_false.z * 1000));
    };
    struct Item { const char* what; sim::Vec to; double creep; };
    for (const Item& i : {Item{"50 m north", {50, 0, 0}, 0}, Item{"5 km south-west", {-3500, 3500, 0}, 0}, Item{"300 m up", {0, 0, 300}, 0}, Item{"300 m down", {0, 0, -300}, 0},
                          Item{"3 m up, just above the limit", {0, 0, 3}, 0}, Item{"creeps north with 5 m/s", {}, 5}}) {
        const sim::Vec from = g_world.pos;
        const uint32_t seen = flight::g_count.gps_false;
        g_false = i.to; g_creep = i.creep;
        std::printf("  the GPS position is false: %s\n", i.what);
        const double far = i.creep != 0 ? 8 : 3;         // a creep is noticed late: 6 m of the 75 m were followed on 2026-12-27
        check_holds(co_await watch(15), 15, 5, far, 3);
        check(flight::g_count.gps_false > seen, "  noticed, times", flight::g_count.gps_false - seen);
        g_false = {}; g_creep = 0;
        check_holds(co_await watch(8), 8, 5, 3, 3);
        check(std::hypot(g_world.pos.x - from.x, g_world.pos.y - from.y) < far, "  the GPS is right again: still at its place, m", std::hypot(g_world.pos.x - from.x, g_world.pos.y - from.y));
    }
}
// The position jumps on the way home and stays false: it lands at home all the same.
Task<void> gps_jump_rth() {
    co_await fly_out();
    mode(2000); co_await wait(2);
    g_false = {60, -40, 80}; g_creep = 0;
    g_world.alter = [](pkt::Tlp64& t) {
        if (t.wire.tag != pkt::kGps) return;
        pkt::put<int32_t>(t, 4, pkt::get<int32_t>(t, 4) + int32_t(g_false.x / 0.0111319));
        pkt::put<int32_t>(t, 8, pkt::get<int32_t>(t, 8) - int32_t(g_false.y / 0.0111319 / 0.677));
        pkt::put<int32_t>(t, 12, pkt::get<int32_t>(t, 12) + int32_t(g_false.z * 1000));
    };
    co_await land_at_home("return home with a GPS that jumped 72 m sideways and 80 m up");
}
template <int kAt> void hold_axis(pkt::Tlp64& t) { if (t.wire.tag == pkt::kImu) pkt::put_be16(t.wire.payload + kAt, 5); }
Task<void> dead_axis() {
    co_await wait(12);
    int axis = 0;
    for (const auto alter : {hold_axis<2>, hold_axis<4>, hold_axis<6>, hold_axis<8>, hold_axis<10>, hold_axis<12>}) {
        g_world.alter = alter;
        std::printf("  axis %d of the IMU stands still\n", axis++);
        co_await try_arm(15, "  refused to arm");
    }
    g_world.alter = nullptr;
    co_await climb_and_hold(8);
    co_await wait(5);
    check(st().armed && (st().arming_flags & (1u << 15)) == 0, "all axes good again: arms and flies", st().arming_flags);
}
// A fault of the E902 puts a packet behind every IMU sample. The control step must not wait for an empty queue that never comes ([SPEC-IR-11]).
Task<void> packets_behind() {
    co_await climb_and_hold(5);
    const double h = g_world.pos.z;
    for (const int kind : {1, 2}) {
        g_world.packet_behind_imu = kind;
        const auto before = flight::g_count;
        co_await wait(5);
        const uint32_t imu = flight::g_count.imu - before.imu, steps = flight::g_count.motor_packets - before.motor_packets;
        check(flight::g_count.unknown - before.unknown >= imu - 2, kind == 1 ? "a packet with an unknown tag behind every IMU sample, 5 s" : "a packet of another type behind every IMU sample, 5 s", flight::g_count.unknown - before.unknown);
        check(steps + 2 >= imu / 2 && steps <= imu / 2 + 2, "  still one control step for every two IMU samples", steps);
        check(st().armed && std::fabs(g_world.pos.z - h) < 1, "  holds its height, m", g_world.pos.z);
    }
}
// The IMU does not sample every 250 us: every filter would sit at another frequency. No arming ([SPEC-IR-11]).
Task<void> imu_rate() {
    g_world.imu_keep_every = 80;
    co_await wait(11);
    std::printf("  50 Hz since the start: %u samples in 11 s\n", flight::g_count.imu);
    co_await try_arm(15, "  refused to arm");
    g_world.imu_keep_every = 0;
    g_world.imu_drop_every = 2;
    co_await wait(1);
    std::printf("  2 kHz: a sample every 500 us\n");
    co_await try_arm(15, "  refused to arm");
    g_world.imu_drop_every = 0;
    g_world.imu_clock = 0.5;
    std::printf("  8 kHz: a sample every 125 us\n");
    co_await try_arm(15, "  refused to arm");
    g_world.imu_clock = 1;
    co_await climb_and_hold(8);
    check(st().armed && (st().arming_flags & (1u << 15)) == 0, "4 kHz again: arms and flies", st().arming_flags);
}
// The time rule puts a step off (a packet came late), then the IMU stops. The step that waits must not run on the next packet of another
// kind ([SPEC-IR-11]). Needs INAV_SIM_TICK_US=50: with 250 no packet can arrive between two samples.
Task<void> stale_step() {
    check(std::getenv("INAV_SIM_TICK_US") != nullptr, "this flight needs INAV_SIM_TICK_US=50", 0);
    co_await climb_and_hold(5);
    uint32_t m = flight::g_count.motor_packets;
    for (;;) { co_await wait(0.00005); if (flight::g_count.motor_packets != m) break; }
    const uint64_t step_at = sim_now_us() / 250 * 250;            // the IMU tick at which a step ran
    while (sim_now_us() < step_at + 300) co_await wait(0.00005);
    g_world.imu_delay_us = 200;                                    // the second packet of the next pair arrives 200 us late
    while (sim_now_us() < step_at + 1050) co_await wait(0.00005); // late step at +700; IMU at +750 and +1000: only 300 us after it
    g_world.imu_on = g_world.rc_on = g_world.mag_on = g_world.gps_on = g_world.battery_on = false;
    const uint32_t before = flight::g_count.motor_packets;
    co_await wait(0.150);
    check(flight::g_count.motor_packets == before, "no packets for 150 ms: no control step", flight::g_count.motor_packets - before);
    g_world.rc_on = true;                                          // RC packets only
    co_await wait(0.025);
    check(flight::g_count.rc > 0 && flight::g_count.motor_packets == before, "RC packets 150 ms after the last IMU sample: no control step on old data", flight::g_count.motor_packets - before);
    g_world.imu_on = g_world.mag_on = g_world.gps_on = g_world.battery_on = true;
    co_await wait(3);
    check(st().armed && !g_world.on_ground, "IMU back after 175 ms: still flying, height m", g_world.pos.z);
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
// Linux holds the flight thread longer than the FPGA waits (20 ms): the motors stop in the air and start again.
Task<void> stall_long() {
    g_queue_overflows = true;
    co_await climb_and_hold(12);
    for (const int ms : {30, 60, 150}) {
        std::printf("  held up for %d ms\n", ms);
        const double height = g_world.pos.z;
        sim_stall_us(uint64_t(ms) * 1000);
        check_holds(co_await watch(8), 8, 8, 1, 2);
        near("  back at its height, m", g_world.pos.z, height, 1);
    }
    sim_stall_us(400'000);
    co_await wait(0.1);
    check(!st().armed && g_world.command[0] == 0, "held up for 400 ms: disarmed in the air, motors stay off", st().armed);
}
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
// Without position hold and GPS: the pilot holds the height by eye, as a person at the sticks would.
Task<void> pilot(double seconds, double height, int a, int e, int r) {
    for (double t = 0; t < seconds; t += 0.05) {
        const double wanted = std::clamp((height - g_world.pos.z) * 0.8, -1.5, 1.5);
        sticks(a, e, int(std::clamp(1390 + 120 * (wanted - g_world.vel.z), 1100.0, 1800.0)), r);
        co_await wait(0.05);
    }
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
// The GPS goes on sending, but always the same solution, in wind.
Task<void> gps_repeats() {
    co_await climb_and_hold(12);
    g_world.wind = {0, -3, 0};
    co_await wait(5);
    const auto from = g_world.pos;
    g_world.gps_repeat = true;
    co_await wait(5);
    show("5 s of the same solution");
    check(!st().gps_fix, "INAV takes the GPS as lost", st().gps_fix);
    check(flight::g_count.gps_false > 10, "counted as false, times", flight::g_count.gps_false);
    g_world.gps_repeat = false;
    co_await wait(15);
    check(st().gps_fix && st().armed, "measured again: used again", st().gps_fix);
    check(std::hypot(g_world.pos.x - from.x, g_world.pos.y - from.y) < 40, "way in these 20 s, m", std::hypot(g_world.pos.x - from.x, g_world.pos.y - from.y));
}
// The GPS talks but has no fix, and the pilot holds the yaw stick right, with which INAV's own default arms.
Task<void> no_fix() {
    g_world.gps_fix = 0;
    co_await wait(12);
    for (const int yaw : {1500, 2000}) {
        sticks(1500, 1500, 1000, yaw); co_await wait(1);
        g_world.rc[4] = 2000; co_await wait(1);
        check(!st().armed && g_world.command[0] == 0, "no GPS fix: does not arm, yaw stick at", yaw);
        g_world.rc[4] = 1000; co_await wait(0.5);
    }
    g_world.gps_fix = 3; sticks(1500, 1500, 1000, 1500); co_await wait(5);
    g_world.rc[4] = 2000; co_await wait(1);
    check(st().armed, "with a fix it arms", st().armed);
}

// The E902 or the FPGA starts again in the air. The motors stop and must come back by themselves.
Task<void> board_restarts() {
    check(sim::board::on(), "this flight needs INAV_SIM_BOARD", sim::board::on());
    co_await climb_and_hold(15);
    const double h = g_world.pos.z;
    const struct { const char* what; void (*fault)(uint64_t); double off_s; } faults[] = {
        {"the FPGA starts again", sim::board::restart_fpga, 0.05}, {"the E902 starts again", sim::board::restart_e902, 0.05}};
    for (const auto& f : faults) {
        std::printf("  %s, gone for %.0f ms\n", f.what, f.off_s * 1000);
        const uint32_t enabled = sim::board::enabled();
        f.fault(static_cast<uint64_t>(f.off_s * 1e6));
        double lowest = h, tilt = 0;
        bool stopped = false;
        for (int i = 0; i < 1000; ++i) {
            co_await wait(0.005);
            stopped = stopped || g_world.command[0] == 0;
            lowest = std::min(lowest, g_world.pos.z);
            tilt = std::max({tilt, std::fabs(g_world.roll_deg()), std::fabs(g_world.pitch_deg())});
        }
        check(stopped, "  the motors stopped meanwhile", stopped);
        check(st().armed && !st().failsafe, "  INAV flies on", st().armed);
        check(h - lowest < 2, "  lost height, m", h - lowest);
        check(tilt < 20, "  largest tilt, deg", tilt);
        if (f.fault == sim::board::restart_fpga) check(sim::board::enabled() == enabled + 1, "  outputs switched on again, times", sim::board::enabled() - enabled);
        co_await wait(3);
        near("  height 8 s later, m", g_world.pos.z, h, 1);
    }
    check(board_link::counters().restarts == 1, "Linux saw one restart of the E902", board_link::counters().restarts);
}

// The FPGA is gone so long that the aircraft has fallen. Its motors must not start by themselves when it is back.
Task<void> fpga_gone() {
    check(sim::board::on(), "this flight needs INAV_SIM_BOARD", sim::board::on());
    const struct { const char* what; void (*fault)(uint64_t); } faults[] = {{"the FPGA is off for 3 s", sim::board::restart_fpga}, {"its cable is off for 3 s", sim::board::unplug_fpga}};
    for (const auto& f : faults) {
        co_await climb_and_hold(12);
        std::printf("  %s\n", f.what);
        const uint32_t told = flight::g_count.held_disarms;
        f.fault(3'000'000); co_await wait(3);
        check(!st().armed && flight::g_count.held_disarms == told + 1 && g_world.on_ground, "  fallen; the E902 said that it holds the motors, and INAV disarmed", st().armed);
        int highest = 0;
        for (int i = 0; i < 400; ++i) { co_await wait(0.005); for (const auto m : g_world.command) highest = std::max(highest, int(m)); }
        check(highest == 0, "  2 s after it is back, arm switch still on: motors never started, highest command", highest);
        sim::board::restart_e902(50'000);                           // the hold was in its memory
        for (int i = 0; i < 600; ++i) { co_await wait(0.005); for (const auto m : g_world.command) highest = std::max(highest, int(m)); }
        check(!st().armed && highest == 0, "  the E902 starts again (50 ms): motors never started, highest command", highest);
        g_world.rc[4] = 1000; sticks(1600, 1500, 1000, 1500); co_await wait(1);
        check(!st().armed, "  arm switch off", st().armed);
        mode(1000); sticks(1500, 1500, 1000, 1500); co_await wait(8);
    }
    co_await climb_and_hold(12);                       // switched off and on again: it flies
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

Task<void> main_task() {
    sim_run_packets();
    std::printf("scenario %s\n", g_name.c_str());
    struct Item { const char* name; Task<void> (*fn)(); };
    static const Item items[] = {{"axes", axes}, {"hover", hover}, {"wind", wind}, {"sticks", sticks_test}, {"rth", rth}, {"rc_loss", rc_loss}, {"rc_loss_short", rc_loss_short},
                                 {"switched_off", switched_off}, {"imu_loss", imu_loss}, {"imu_frozen", imu_frozen}, {"imu_stuck", imu_stuck}, {"imu_dropped", imu_dropped}, {"stall", stall}, {"bad_values", bad_values}, {"mag_loss", mag_loss}, {"gps_loss", gps_loss}, {"gps_and_rc_loss", gps_and_rc_loss}, {"no_arm", no_arm}, {"bad_packets", bad_packets}, {"bad_messages", bad_messages},
                                 {"damaged_packets", damaged_packets}, {"gps_jump", gps_jump}, {"gps_jump_rth", gps_jump_rth}, {"dead_axis", dead_axis}, {"stall_long", stall_long}, {"packets_behind", packets_behind}, {"imu_rate", imu_rate}, {"stale_step", stale_step}, {"looptime_changed", looptime_changed}, {"angle_mode", angle_mode},
                                 {"frame_heavy", other_aircraft}, {"frame_light", other_aircraft}, {"frame_slow_motors", other_aircraft}, {"frame_more_inertia", other_aircraft},
                                 {"frame_less_inertia", other_aircraft}, {"vibration", other_aircraft}, {"vibration_40", other_aircraft}, {"vibration_60", other_aircraft}, {"gusts", other_aircraft},
                                 {"battery", battery}, {"no_battery", no_battery}, {"calm_landing", calm_landing}, {"battery_comp", battery}, {"rc_repeated", rc_repeated}, {"board_restarts", board_restarts}, {"fpga_gone", fpga_gone}, {"high_landing", high_landing}, {"gps_repeats", gps_repeats}, {"switch_in_failsafe", switch_in_failsafe}, {"no_fix", no_fix}};
    bool found = false;
    for (const auto& i : items) if (g_name == i.name) { found = true; co_await i.fn(); }
    if (!found) { std::printf("unknown scenario\n"); g_failed = 1; }
    if (!g_queue_overflows && flight::g_rx.rejected() != 0) check(false, "packets lost in the queue", flight::g_rx.rejected());
    const auto& c = flight::g_count;
    if (g_world.alter == nullptr && g_name.find("damaged") == std::string::npos && g_name != "gps_repeats" && g_name != "fpga_gone")   // a crash looks like a jump
         check(c.gps_false == 0, "a good GPS is never called false, times", c.gps_false);
    std::printf("  packets: imu %u (missing %u) compass %u gps %u rc %u unknown %u, motor commands %u, INAV tasks run %u, %.1f s, battery %u\n", c.imu, c.imu_missed, c.mag, c.gps, c.rc, c.unknown, c.motor_packets, st().tasks_run, sim_now_us() * 1e-6, c.battery);
    if (sim::board::on()) {
        const auto l = board_link::counters();
        const bool faults = g_name == "board_restarts" || g_name == "fpga_gone";
        check(l.taken > 1000 && l.motors_not_sent < (faults ? 200u : 1u), "through the board's memory: motor commands not sent", l.motors_not_sent);
        if (!faults) check(l.lost == 0 && sim::board::old_commands() == 0, "  packets lost and commands too old", l.lost + sim::board::old_commands());
        check(sim::board::worst_us() <= 1000, "  oldest IMU sample behind a motor command, us", sim::board::worst_us());
    }
    std::printf("%s: %s\n", g_name.c_str(), g_failed ? "FAILED" : "passed");
    gyro_filters_report();
    if (!profile::finish()) std::printf("recording: not all of it could be written\n");
    (void)abx_settings_finish();
    std::fflush(stdout);                     // not all files: the writer thread may hold the recording
    std::_Exit(g_failed ? 1 : 0);
}
}  // namespace

bool sim_spawn_scenario() { return (!sim::board::on() || sim::board::start()) && abstractx::spawn(main_task(), "scenario"); }
extern "C" void sim_settings_hook(void) { const char* t = std::getenv("INAV_SIM_FAILSAFE_THROTTLE");
    port_sim_settings(t ? std::atoi(t) : 1370);
    if (std::getenv("INAV_SIM_ALL_FILTERS")) port_sim_all_filters();
    if (g_name == "battery_comp") port_sim_throttle_compensation();
    if (std::getenv("INAV_SIM_BAD_SETTINGS")) port_sim_bad_settings();
 }
