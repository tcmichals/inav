// SPDX-License-Identifier: GPL-3.0-or-later
// Flights with a pass or fail result. INAV_SIM names the flight. Expected values come from the movement of the aircraft.
// Here: what all flights share, and the end of every flight. The flights are in flights_*.cpp.
#include "flights.hpp"
#include "gyro_filters.h"

void sim_run_packets();

namespace sim::fly {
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
uint32_t lost_on_links(const links::Report& r) {
    uint32_t n = r.extra + r.e902.missing + r.fpga.fpga_errors + r.fpga.bad_crc;
    for (const uint32_t k : r.lost.n) n += k;
    return n;
}
void refused_for(uint32_t reasons, const char* what) { check((st().arming_flags & reasons) != 0, what, st().arming_flags); }   // fc/runtime_config.h
Task<void> try_arm(int bit, const char* what) {
    co_await wait(1);
    g_world.rc[4] = 2000; co_await wait(0.5);
    check(!st().armed && g_world.command[0] == 0, what, st().armed);
    refused_for(1u << bit, "  INAV names the reason");
    g_world.rc[4] = 1000; co_await wait(0.5);
}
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
// Without position hold and GPS: the pilot holds the height by eye, as a person at the sticks would.
Task<void> pilot(double seconds, double height, int a, int e, int r) {
    for (double t = 0; t < seconds; t += 0.05) {
        const double wanted = std::clamp((height - g_world.pos.z) * 0.8, -1.5, 1.5);
        sticks(a, e, int(std::clamp(1390 + 120 * (wanted - g_world.vel.z), 1100.0, 1800.0)), r);
        co_await wait(0.05);
    }
}

Task<void> main_task() {
    sim_run_packets();
    std::printf("scenario %s\n", g_name.c_str());
    bool found = false;
    for (const auto group : {normal_flights(), rc_flights(), sensor_flights(), link_flights()})
        for (const auto& f : group) if (g_name == f.name) { found = true; co_await f.fn(); }
    if (!found) { std::printf("unknown scenario\n"); g_failed = 1; }
    if (!g_queue_overflows && flight::g_rx.rejected() != 0) check(false, "packets lost in the queue", flight::g_rx.rejected());
    const auto& c = flight::g_count;
    if (g_world.alter == nullptr && g_name.find("damaged") == std::string::npos && g_name != "gps_repeats" && g_name != "fpga_gone")   // a crash looks like a jump
         check(c.gps_false == 0, "a good GPS is never called false, times", c.gps_false);
    std::printf("  packets: imu %u (missing %u) compass %u gps %u rc %u unknown %u, motor commands %u, INAV tasks run %u, %.1f s, battery %u\n", c.imu, c.imu_missed, c.mag, c.gps, c.rc, c.unknown, c.motor_packets, st().tasks_run, sim_now_us() * 1e-6, c.battery);
    if (sim::board::on()) {
        const auto l = board_link::counters();
        const bool faults = g_name == "board_restarts" || g_name == "fpga_gone" || g_name == "link_faults";
        check(l.taken > 1000 && l.motors_not_sent < (faults ? 200u : 1u), "through the board's memory: motor commands not sent", l.motors_not_sent);
        if (!faults) check(l.lost == 0 && sim::board::old_commands() == 0, "  packets lost and commands too old", l.lost + sim::board::old_commands());
        check(sim::board::worst_us() <= 1000, "  oldest IMU sample behind a motor command, us", sim::board::worst_us());
        const auto& r = flight::g_links.report();                 // [SPEC-IR-39]
        check(r.pages > 0 && r.e902.taken > 0 && r.fpga.sent > 0, "  the E902's pages of counts arrived, times", r.pages);
        if (!faults) check(lost_on_links(r) == 0 && r.e902_restarts == 0, "  counted at both ends of every link: lost, damaged or too many", lost_on_links(r));
        std::printf("  links: E902 to INAV sent %u %u %u %u %u %u arrived %u %u %u %u %u %u (imu gps compass rc battery held), extra %u; INAV to E902 given %u taken %u missing %u; "
                    "to FPGA sent %u not sent %u refused by it %u, from FPGA received %u bad %u, rounds without answer %u\n",
                    r.sent.n[0], r.sent.n[1], r.sent.n[2], r.sent.n[3], r.sent.n[4], r.sent.n[5], r.arrived.n[0], r.arrived.n[1], r.arrived.n[2], r.arrived.n[3], r.arrived.n[4], r.arrived.n[5],
                    r.extra, r.motors_given, r.e902.taken, r.e902.missing, r.fpga.sent, r.fpga.not_sent, r.fpga.fpga_errors, r.fpga.received, r.fpga.bad_crc, r.fpga.no_answer);
    }
    std::printf("%s: %s\n", g_name.c_str(), g_failed ? "FAILED" : "passed");
    gyro_filters_report();
    if (!profile::finish()) std::printf("recording: not all of it could be written\n");
    (void)abx_settings_finish();
    std::fflush(stdout);                     // not all files: the writer thread may hold the recording
    std::_Exit(g_failed ? 1 : 0);
}
}  // namespace sim::fly

bool sim_spawn_scenario() { return (!sim::board::on() || sim::board::start()) && abstractx::spawn(sim::fly::main_task(), "scenario"); }
extern "C" void sim_settings_hook(void) { const char* t = std::getenv("INAV_SIM_FAILSAFE_THROTTLE");
    port_sim_settings(t ? std::atoi(t) : 1370);
    if (std::getenv("INAV_SIM_ALL_FILTERS")) port_sim_all_filters();
    if (sim::fly::g_name == "battery_comp") port_sim_throttle_compensation();
    if (std::getenv("INAV_SIM_BAD_SETTINGS")) port_sim_bad_settings();
 }
