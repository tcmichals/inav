// SPDX-License-Identifier: GPL-3.0-or-later
// @verifies [SPEC-IR-03] [SPEC-IR-11] [SPEC-IR-12] [SPEC-IR-21] [SPEC-IR-22] [SPEC-IR-24] [SPEC-IR-25] [SPEC-IR-29] [SPEC-IR-31] [SPEC-IR-32] [SPEC-IR-33] [SPEC-IR-34] [SPEC-IR-35] [SPEC-IR-39] docs/SPECIFICATION.md
// Linux held up, packets that should not be there, and the E902 and the FPGA gone or started again.
#include "flights.hpp"

namespace sim::fly {
namespace {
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
Task<void> bad_packets() {
    co_await climb_and_hold(5);
    for (int i = 0; i < 200; ++i) {
        pkt::Tlp64 t = pkt::make(static_cast<pkt::Tag>(10 + i % 40));    // 10 is the counts packet: one with no page name is unknown too
        for (auto& b : t.wire.payload) b = 0x7F;
        (void)flight::g_rx.try_push(t);
        co_await wait(0.01);
    }
    check(flight::g_count.unknown == 200, "unknown packets counted and dropped", flight::g_count.unknown);
    check(st().armed && std::fabs(g_world.roll_deg()) < 5 && g_world.pos.z > 3, "still flying level, height m", g_world.pos.z);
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
// Packets lost and damaged on purpose, on every link and of every kind: each one has to be in the counts of both ends, no more and no
// less ([SPEC-IR-39]). The checkout reads the last line and compares it with the recording.
Task<void> link_faults() {
    check(sim::board::on(), "this flight needs INAV_SIM_BOARD", sim::board::on());
    co_await climb_and_hold(8);
    co_await wait(2.2);                                             // two pages of counts
    const auto before = flight::g_links.report();
    check(before.pages >= 2 && lost_on_links(before) == 0, "before the faults: pages of counts, and nothing lost", lost_on_links(before));
    const uint32_t gaps = flight::g_count.imu_missed, in_memory = board_link::counters().lost;
    const struct { pkt::Kind kind; const char* name; int lose, damage; } to_inav[] = {
        {pkt::kKindImu, "imu", 3, 2}, {pkt::kKindMag, "compass", 2, 1}, {pkt::kKindGps, "gps", 1, 1}, {pkt::kKindRc, "rc", 1, 1}, {pkt::kKindBattery, "battery", 1, 0}};
    const int motors_lost = 4, motors_damaged = 2, to_fpga = 3, from_fpga = 2;
    int damaged = 0;
    for (const auto& f : to_inav) {
        sim::board::lose_to_linux(f.kind, f.lose); co_await wait(0.6);
        sim::board::damage_to_linux(f.kind, f.damage); co_await wait(0.6);
        damaged += f.damage;
    }
    sim::board::lose_from_linux(motors_lost); co_await wait(0.3);
    sim::board::damage_from_linux(motors_damaged); co_await wait(0.3);
    sim::board::damage_to_fpga(to_fpga); co_await wait(0.3);
    sim::board::damage_from_fpga(from_fpga); co_await wait(0.3);
    co_await wait(2.2);                                             // the pages that count them
    const auto& r = flight::g_links.report();
    std::string put_in = "  link faults put in:";
    for (const auto& f : to_inav) {
        const uint32_t lost = r.lost.n[f.kind];
        check(lost == uint32_t(f.lose + f.damage), (std::string("E902 to INAV, lost and damaged on purpose, counted as lost: ") + f.name).c_str(), lost);
        put_in += std::string(" ") + f.name + " " + std::to_string(f.lose + f.damage);
    }
    check(r.lost.n[pkt::kKindHeld] == 0 && r.extra == 0 && r.e902_restarts == 0, "nothing else lost, none too many, no restart", r.extra);
    check(flight::g_count.imu_missed - gaps == 5, "the IMU's time stamps say the same, missing", flight::g_count.imu_missed - gaps);
    check(board_link::counters().lost - in_memory == uint32_t(damaged), "the shared memory found the damaged ones itself", board_link::counters().lost - in_memory);
    check(r.e902.missing == uint32_t(motors_lost + motors_damaged), "INAV to E902: motor commands missing at the E902", r.e902.missing);
    check(r.motors_given >= r.e902.last_number && r.e902.taken + r.e902.missing <= r.e902.last_number, "  its numbers fit INAV's: taken", r.e902.taken);
    check(r.fpga.fpga_errors == uint32_t(to_fpga), "E902 to FPGA: commands the FPGA refused", r.fpga.fpga_errors);
    check(r.fpga.bad_crc == uint32_t(from_fpga), "FPGA to E902: answers with a wrong checksum", r.fpga.bad_crc);
    check(st().armed && std::fabs(g_world.roll_deg()) < 5 && std::fabs(g_world.pitch_deg()) < 5 && g_world.pos.z > 6, "still flying level, height m", g_world.pos.z);
    std::printf("%s motors %d to_fpga %d from_fpga %d\n", put_in.c_str(), motors_lost + motors_damaged, to_fpga, from_fpga);
}

const Flight kFlights[] = {
    {"stall", stall}, {"bad_packets", bad_packets}, {"stall_long", stall_long}, {"packets_behind", packets_behind}, {"stale_step", stale_step},
    {"board_restarts", board_restarts}, {"fpga_gone", fpga_gone}, {"link_faults", link_faults}
};
}  // namespace

std::span<const Flight> link_flights() { return kFlights; }
}  // namespace sim::fly
