// SPDX-License-Identifier: GPL-3.0-or-later
// @verifies [SPEC-IR-03] [SPEC-IR-11] [SPEC-IR-12] [SPEC-IR-21] [SPEC-IR-22] [SPEC-IR-24] [SPEC-IR-25] [SPEC-IR-29] [SPEC-IR-31] [SPEC-IR-32] [SPEC-IR-33] [SPEC-IR-34] [SPEC-IR-35] docs/SPECIFICATION.md
// Sensors that are gone, stand still or lie: IMU, compass, GPS.
#include "flights.hpp"

namespace sim::fly {
namespace {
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

const Flight kFlights[] = {
    {"imu_loss", imu_loss}, {"imu_frozen", imu_frozen}, {"imu_stuck", imu_stuck}, {"imu_dropped", imu_dropped}, {"bad_values", bad_values},
    {"mag_loss", mag_loss}, {"gps_loss", gps_loss}, {"gps_and_rc_loss", gps_and_rc_loss}, {"damaged_packets", damaged_packets},
    {"gps_jump", gps_jump}, {"gps_jump_rth", gps_jump_rth}, {"dead_axis", dead_axis}, {"imu_rate", imu_rate}, {"gps_repeats", gps_repeats},
    {"no_fix", no_fix}
};
}  // namespace

std::span<const Flight> sensor_flights() { return kFlights; }
}  // namespace sim::fly
