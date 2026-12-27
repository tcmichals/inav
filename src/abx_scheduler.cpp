// SPDX-License-Identifier: GPL-3.0-or-later
// @impl [SPEC-IR-03] [SPEC-IR-11] [SPEC-IR-24] docs/SPECIFICATION.md
// AbstractX in the place of INAV's scheduler ([SPEC-FLIGHT-15] item 3): coroutines wait for a packet or a time and then
// run INAV's own task functions. All of it runs on one thread, so no two INAV functions ever overlap.
#include "abx_scheduler.hpp"
#include "board_link.hpp"
#include "gps_check.hpp"
#include "output.hpp"
#include "profile.hpp"
#include "realtime_setup.hpp"
#include "abstractx/deadline.hpp"
#include "abstractx/host/posix_host.hpp"
#include <utility>
#include <algorithm>
#include <cstdio>
#include <cstdlib>

using abstractx::coro::Task;
bool sim_spawn_scenario();
namespace {
constexpr uint32_t kImuLostUs = 200'000;
uint64_t g_last_imu_us = 0;
uint64_t g_sample_ns = 0;    // the E902's time stamp of the newest IMU sample
uint32_t g_imu_since_pid = 0;

uint64_t g_imu_taken = 0;   // profiler: when the IMU packet now being worked on was taken

void run(int index) {
    const uint64_t start = profile::on() ? profile::now() : 0;
    port_run_task(index);
    profile::span(profile::kTask + static_cast<uint32_t>(index), start);
}
void run(port_task_t t) { run(port_task_index(t)); }

// A packet that comes again, or a chip whose values stand still, is not a measurement ([SPEC-IR-11]). Noise alone changes the last digits of a
// working ICM-42688-P in nearly every sample, so 80 equal samples in a row (20 ms at 4 kHz) mean that it stopped.
class NewImuData {
public:
    bool operator()(const pkt::Tlp64& t) {
        const bool numbered = t.wire.sequence != 0 || t.wire.timestamp_ns != 0;
        const bool again = seen_ && numbered && t.wire.sequence == last_.wire.sequence && t.wire.timestamp_ns == last_.wire.timestamp_ns;
        const bool equal = seen_ && std::memcmp(t.wire.payload + 2, last_.wire.payload + 2, 12) == 0;
        equal_ = equal ? equal_ + 1 : 0;
        last_ = t;
        seen_ = true;
        return !again && equal_ < kStoodStill;
    }
private:
    static constexpr uint32_t kStoodStill = 80;
    pkt::Tlp64 last_{};
    uint32_t equal_ = 0;
    bool seen_ = false;
};
NewImuData is_new;

// One axis of a chip can fail alone. Its value then stands still while the others move ([SPEC-IR-24]). 400 equal samples are 0.1 s; a value
// at the end of its range is a fast turn, not a fault.
class DeadAxis {
public:
    bool operator()(const uint8_t* values) {                       // six values: accelerometer x y z, gyro x y z
        bool dead = false;
        for (size_t i = 0; i < 6; ++i) {
            const int16_t v = pkt::be16(values + 2 * i);
            equal_[i] = v == last_[i] && v < 32767 && v > -32767 ? equal_[i] + 1 : 0;
            last_[i] = v;
            dead = dead || equal_[i] >= 400;
        }
        return dead;
    }
private:
    int16_t last_[6]{};
    uint32_t equal_[6]{};
};
DeadAxis dead_axis;
GpsCheck gps_check;

// IMU samples that never arrived, from the gaps between their time stamps: the E902 stamps its packets but does not number them ([SPEC-IR-15]).
class MissedImuData {
public:
    uint32_t operator()(uint64_t stamp_ns) {
        const uint64_t before = std::exchange(last_ns_, stamp_ns);
        if (before == 0 || stamp_ns <= before) return 0;           // the first one, or the E902 restarted and its clock too
        const uint64_t gap = stamp_ns - before;
        period_ns_ = period_ns_ == 0 ? gap : std::min(period_ns_, gap);
        return static_cast<uint32_t>((gap + period_ns_ / 2) / period_ns_ - 1);
    }
private:
    uint64_t last_ns_ = 0, period_ns_ = 0;                         // period: the shortest gap seen
};
MissedImuData missed;

// Sensor and RC packets, in the order they arrive.
Task<void> packets() {
    for (;;) {
        const pkt::Tlp64 t = co_await flight::g_rx.pop();
        const uint8_t* p = t.wire.payload;
        if (t.wire.type != static_cast<uint8_t>(abstractx::TlpType::DmaStream)) { ++flight::g_count.unknown; continue; }
        switch (t.wire.tag) {
        case pkt::kImu: {
            const int16_t acc[3] = {pkt::be16(p + 2), pkt::be16(p + 4), pkt::be16(p + 6)};
            const int16_t gyro[3] = {pkt::be16(p + 8), pkt::be16(p + 10), pkt::be16(p + 12)};
            if (!is_new(t)) { ++flight::g_count.imu_old; break; }
            flight::g_count.imu_missed += missed(t.wire.timestamp_ns);
            g_sample_ns = t.wire.timestamp_ns;
            g_imu_taken = profile::on() ? profile::now() : 0;
            port_imu(gyro, acc);
            port_imu_axis_dead(dead_axis(p + 2));
            g_last_imu_us = port_micros();
            ++flight::g_count.imu;
            run(PORT_TASK_GYRO);                                   // always gyro first, then control
            // After a pause of the flight thread, the packets that waited all go into the gyro average, and one control step follows. A step for
            // each would see almost no time between them, and the D-term divides by that time ([SPEC-IR-11]).
            // INAV's scheduler keeps the time between two steps above the period; a quarter less is allowed here for packets that come early.
            if (++g_imu_since_pid >= port_pid_divider() && flight::g_rx.empty() &&
                port_micros() - port_task_last_run_us(port_task_index(PORT_TASK_PID)) >= port_task_period_us(port_task_index(PORT_TASK_PID)) * 3 / 4) {
                g_imu_since_pid = 0;
                run(PORT_TASK_PID);
                port_realtime_callbacks();
            }
            break;
        }
        case pkt::kMag: {
            const int16_t f[3] = {pkt::be16(p), pkt::be16(p + 2), pkt::be16(p + 4)};
            port_mag(f);
            ++flight::g_count.mag;
            run(PORT_TASK_COMPASS);
            break;
        }
        case pkt::kGps: {
            if (!pkt::gps_layout_ok(t)) { ++flight::g_count.unknown; break; }   // an E902 program of another version
            port_gps_t g = pkt::parse_gps(t);
            port_status_t s;
            port_status(&s);
            const bool old = s.armed && gps_check.stands_still(g, port_micros());   // on the ground a receiver may hold its position
            if (!old) gps_check(g, port_micros(), s.armed);
            flight::g_count.gps_false = gps_check.jumps + gps_check.false_speeds + gps_check.repeated;
            if (old) break;                                        // INAV notices that the GPS is gone
            port_gps(&g);
            ++flight::g_count.gps;
            run(PORT_TASK_GPS);
            break;
        }
        case pkt::kRc: {
            uint16_t us[pkt::kRcChannels];
            std::memcpy(us, p, sizeof us);
            port_rc(us, pkt::kRcChannels);
            ++flight::g_count.rc;
            run(PORT_TASK_RX);
            break;
        }
        case pkt::kBattery:                                        // INAV's battery task reads it when it runs
            ++(port_battery(pkt::get<uint16_t>(t, 0), pkt::get<uint16_t>(t, 2)) ? flight::g_count.battery : flight::g_count.battery_bad);
            break;
        default: ++flight::g_count.unknown;                        // never read as another sensor
        }
    }
}

// One per INAV task. period 0 = the period INAV gave it. A sensor task that ran on a packet is not due yet.
Task<int> periodic(int index, uint32_t fixed_period) {
    auto& timer = abstractx::hal::get_timer_driver();
    for (;;) {
        const uint32_t period = fixed_period ? fixed_period : port_task_period_us(index);
        const uint64_t due = port_task_last_run_us(index) + period, now = port_micros();
        if (now >= due) {
            run(index);
            // a task that is off, or whose check said no, is asked again one period later
            co_await timer.sleep_us_async(period);
        } else {
            co_await timer.sleep_us_async(static_cast<uint32_t>(due - now));
        }
    }
}

Task<void> imu_watch() {
    auto& timer = abstractx::hal::get_timer_driver();
    for (;;) {
        co_await timer.sleep_us_async(5'000);
        // Without IMU packets the control task does not run, so no motor command goes out either.
        if (g_last_imu_us != 0 && port_micros() - g_last_imu_us > kImuLostUs) {
            port_status_t s;
            port_status(&s);
            if (s.armed) { ++flight::g_count.no_imu_disarms; port_disarm_no_imu(); }
        }
    }
}

bool sim_spawn_dummy;
// All of INAV's other tasks side by side, under one of AbstractX's 16 places for spawned coroutines.
Task<int> tasks_from(int i) {
    // the gyro and control tasks run on IMU packets only
    while (i == port_task_index(PORT_TASK_GYRO) || i == port_task_index(PORT_TASK_PID)) ++i;
    if (i >= port_task_count()) co_return 0;
    uint32_t period = 0;
    if (i == port_task_index(PORT_TASK_COMPASS)) period = 200'000;
    if (i == port_task_index(PORT_TASK_GPS)) period = 20'000;
    if (i == port_task_index(PORT_TASK_RX)) period = 10'000;
    (void)co_await abstractx::coro::when_all(periodic(i, period), tasks_from(i + 1));   // never ends
    co_return 0;
}

Task<void> inav_tasks() { (void)co_await tasks_from(0); }

void start() {
    bool ok = abstractx::init(profile::config()) && abstractx::spawn(packets(), "packets") && abstractx::spawn(imu_watch(), "imu_watch");
    ok = ok && abstractx::spawn(inav_tasks(), "inav_tasks");
    profile::started();
    if (ok && sim_enabled()) ok = sim_spawn_scenario();
    if (ok && !sim_enabled()) board_link::start_or_exit();
    if (!ok) { std::fprintf(stderr, "AbstractX: could not start the INAV tasks\n"); std::exit(1); }
    if (!sim_enabled() && !output::never_waits()) { std::fprintf(stderr, "no second process for the output: a slow terminal could hold up the flight\n"); std::exit(1); }
    // Last, so that the other threads keep all cores. Not in the simulator: it never sleeps and would take a core from the PC.
    if (!sim_enabled()) realtime::start_or_exit();
}
}  // namespace

extern "C" void abx_run_once(void) {
    static bool started = false;
    if (!started) { started = true; start(); }
    if (sim_enabled()) {
        const uint64_t next = abstractx::step();
        const uint64_t now = sim_now_us();
        if (port_task_count() == 0) { if (next != 0) sim_sleep_us(10); return; }   // comparison build: INAV's scheduler waits
        if (next > now) sim_sleep_us(next - now);      // stops early when a packet arrives
        return;
    }
    // The host sleeps until a deadline or a wake; every 100 ms INAV's main loop gets its turn.
    (void)abstractx::posix_host::run_until([](void*) noexcept { return false; }, nullptr, 100'000);
}

extern "C" void abx_motors(const uint16_t* dshot, int count) {
    pkt::Tlp64 t = pkt::make(pkt::kMotors);
    t.wire.timestamp_ns = g_sample_ns;                             // the E902 refuses a command from an old sample ([SPEC-IR-34])
    for (int i = 0; i < count; ++i) {
        pkt::put<uint16_t>(t, static_cast<size_t>(2 * i), dshot[i]);
        flight::g_command_low = std::min<int>(flight::g_command_low, dshot[i]);
        flight::g_command_high = std::max<int>(flight::g_command_high, dshot[i]);
    }
    ++flight::g_count.motor_packets;
    if (flight::g_motor_sink) flight::g_motor_sink(t);
    if (g_imu_taken != 0) { profile::span(profile::kImuToMotor, g_imu_taken); g_imu_taken = 0; }
}
