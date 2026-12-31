// SPDX-License-Identifier: GPL-3.0-or-later
#include "world.hpp"
#include "abx_scheduler.hpp"
#include "board.hpp"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdlib>
#include <pthread.h>
#include <thread>

namespace sim {
World g_world;
namespace {
constexpr double kG = 9.80665, kMass = 1.2, kArm = 0.11, kIxx = 0.011, kIyy = 0.012, kIzz = 0.021;
constexpr double kMaxThrust = kMass * kG, kYawPerN = 0.016, kMotorLag = 0.03, kDrag = 0.35, kSpinDrag = 0.004;
constexpr double kLat = 47.3977, kLon = 8.5456, kAlt = 488.0, kDeclination = 3.0 * M_PI / 180, kDip = 63.0 * M_PI / 180;
constexpr double kEarthRadius = 6371000.0, kFieldCounts = 520.0;
constexpr uint32_t kImuUs = 250, kMagUs = 100'000, kGpsUs = 125'000, kRcUs = 20'000, kBatteryUs = 50'000;
constexpr double kCapacityMah = 5000, kOhm = 0.020, kAmperePerN = 1.3;   // 15 A in a hover

Vec to_world(const std::array<double, 9>& R, Vec b) {
    return {R[0] * b.x + R[1] * b.y + R[2] * b.z, R[3] * b.x + R[4] * b.y + R[5] * b.z, R[6] * b.x + R[7] * b.y + R[8] * b.z};
}
Vec to_body(const std::array<double, 9>& R, Vec w) {
    return {R[0] * w.x + R[3] * w.y + R[6] * w.z, R[1] * w.x + R[4] * w.y + R[7] * w.z, R[2] * w.x + R[5] * w.y + R[8] * w.z};
}
// R = R * exp(omega dt), exactly (Rodrigues)
void turn(std::array<double, 9>& R, Vec w, double dt) {
    const double n = std::sqrt(w.x * w.x + w.y * w.y + w.z * w.z);
    if (n < 1e-12) return;
    const double a = n * dt, s = std::sin(a), c = 1 - std::cos(a), x = w.x / n, y = w.y / n, z = w.z / n;
    const double D[9] = {1 - c * (y * y + z * z), c * x * y - s * z, c * x * z + s * y,
                         c * x * y + s * z, 1 - c * (x * x + z * z), c * y * z - s * x,
                         c * x * z - s * y, c * y * z + s * x, 1 - c * (x * x + y * y)};
    std::array<double, 9> o{};
    for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) for (int k = 0; k < 3; ++k) o[size_t(3 * i + j)] += R[size_t(3 * i + k)] * D[3 * k + j];
    R = o;
}
int16_t s16(double v) { return static_cast<int16_t>(std::lround(std::clamp(v, -32767.0, 32767.0))); }
pkt::Tlp64 g_late{};
uint64_t g_late_at = 0;
void send(pkt::Tlp64 t) {
    if (g_world.alter) g_world.alter(t);
    if (!board::on()) (void)flight::g_rx.try_push(t);
    else if (t.wire.tag != pkt::kRc) board::from_sensor(t);        // the board reads the sticks from the FPGA
}
}  // namespace

double World::noise(double rms) {          // sum of uniforms, repeatable
    double s = 0;
    for (int i = 0; i < 4; ++i) { rng ^= rng << 13; rng ^= rng >> 7; rng ^= rng << 17; s += double(rng >> 11) / 9007199254740992.0 - 0.5; }
    return s * rms * std::sqrt(3.0);
}
double World::roll_deg() const { return std::atan2(R[7], R[8]) * 180 / M_PI; }
double World::pitch_deg() const { return std::asin(std::clamp(-R[6], -1.0, 1.0)) * 180 / M_PI; }
double World::heading_deg() const { double h = -std::atan2(R[3], R[0]) * 180 / M_PI; return h < 0 ? h + 360 : h; }
double World::distance() const { return std::hypot(pos.x, pos.y); }

void World::step(double dt, uint64_t now_us) {
    // The FPGA stops the motors when no command came for 20 ms.
    const bool live = last_command_us != 0 && now_us - last_command_us <= 20'000;
    double total = 0;
    for (size_t i = 0; i < 4; ++i) {
        const double u = live && command[i] >= 48 ? (command[i] - 48) / 1999.0 : 0.0;
        thrust[i] += (thrust_factor * (weaker ? volt * volt / (16.8 * 16.8) : 1) * kMaxThrust * (0.4 * u + 0.6 * u * u) - thrust[i]) * dt / (lag_factor * kMotorLag);
        total += thrust[i];
    }
    ampere = 0.4 + kAmperePerN * total;
    used_mah += ampere * dt / 3.6;
    charge = std::max(0.0, charge - ampere * dt / 3.6 / kCapacityMah);
    const double cell = charge > 0.1 ? 3.6 + 0.6 * (charge - 0.1) / 0.9 : 3.0 + 6 * charge;
    volt = 4 * cell - kOhm * ampere;
    if (held) { omega = held_rate; vel = accel = {}; turn(R, omega, dt); return; }
    const double rr = thrust[0], fr = thrust[1], rl = thrust[2], fl = thrust[3];
    // Lift on the left turns the left side up (+x). Lift at the rear pushes the nose down (+y).
    // A propeller turning clockwise (1 and 4) pushes the body counter-clockwise (+z).
    const Vec tq{kArm * (rl + fl - rr - fr), kArm * (rr + rl - fr - fl), kYawPerN * (rr + fl - fr - rl)};
    const Vec w = omega;
    omega.x += dt * (tq.x - kSpinDrag * w.x - (kIzz - kIyy) * w.y * w.z) / (inertia_factor * kIxx);
    omega.y += dt * (tq.y - kSpinDrag * w.y - (kIxx - kIzz) * w.z * w.x) / (inertia_factor * kIyy);
    omega.z += dt * (tq.z - kSpinDrag * w.z - (kIyy - kIxx) * w.x * w.y) / (inertia_factor * kIzz);
    const Vec up = to_world(R, {0, 0, total});
    if (gust > 0) {                          // noise through a one second filter, scaled to the wanted rms
        const double k = std::sqrt(2 * dt);
        gust_now = {gust_now.x * (1 - dt) + k * noise(gust), gust_now.y * (1 - dt) + k * noise(gust), gust_now.z * (1 - dt) + k * noise(gust / 3)};
    }
    const Vec air{wind.x + gust_now.x, wind.y + gust_now.y, wind.z + gust_now.z};
    const double mass = mass_factor * kMass;
    accel = {(up.x - kDrag * (vel.x - air.x)) / mass, (up.y - kDrag * (vel.y - air.y)) / mass, (up.z - kDrag * (vel.z - air.z)) / mass - kG};
    if (pos.z <= 0 && (vel.z < 0 || accel.z <= 0)) {       // touches or stands on the ground, level
        if (!on_ground) impact_speed = std::max(impact_speed, -vel.z);
        on_ground = true;
        pos.z = 0; vel = accel = omega = {};
        const double h = std::atan2(R[3], R[0]);
        R = {std::cos(h), -std::sin(h), 0, std::sin(h), std::cos(h), 0, 0, 0, 1};
        return;
    }
    on_ground = false;
    vel.x += accel.x * dt; vel.y += accel.y * dt; vel.z += accel.z * dt;
    pos.x += vel.x * dt; pos.y += vel.y * dt; pos.z += vel.z * dt;
    turn(R, omega, dt);
    max_height = std::max(max_height, pos.z);
}

void World::send_due_packets(uint64_t now) {
    if (g_late_at != 0 && now >= g_late_at) { g_late_at = 0; send(g_late); }
    if (imu_on && now % kImuUs == 0) {
        const Vec f = to_body(R, {accel.x, accel.y, accel.z + kG});
        pkt::Tlp64 t = pkt::make(pkt::kImu);
        const double shake = on_ground ? 0 : std::sin(2 * M_PI * shake_hz * static_cast<double>(now) * 1e-6), sg = shake * shake_gyro * M_PI / 180;
        const double acc[3] = {f.x / kG + shake * shake_acc, f.y / kG + shake * shake_acc, f.z / kG + shake * shake_acc}, gyro[3] = {omega.x + sg, omega.y + sg, omega.z + sg}, bias[3] = {0.4, -0.3, 0.2};
        for (int i = 0; i < 3; ++i) {
            pkt::put_be16(t.wire.payload + pkt::kImuAccAt + 2 * i, s16((acc[i] + noise(0.01)) * 2048 + (i == 0 ? 1 : 0)));
            pkt::put_be16(t.wire.payload + pkt::kImuGyroAt + 2 * i, s16((gyro[i] * 180 / M_PI + bias[i] + noise(0.1)) * 16.4));
        }
        ++imu_sequence;
        t.wire.timestamp_ns = static_cast<uint64_t>(static_cast<double>(now) * 1000 * imu_clock);   // like the E902: a time stamp, no number
        if (imu_repeat && imu_sequence > 1) { t = last_imu; }                                    // the link hands over the same packet again
        if (imu_stuck) std::memcpy(t.wire.payload, last_imu.wire.payload, sizeof t.wire.payload);  // new packets, but the chip's values stand still
        last_imu = t;
        if (imu_drop_every && imu_sequence % imu_drop_every == 0) ++imu_dropped;
        else if (imu_keep_every && imu_sequence % imu_keep_every != 0) {}
        else if (imu_delay_us != 0) { g_late = t; g_late_at = now + imu_delay_us; imu_delay_us = 0; }
        else send(t);
        if (packet_behind_imu) {
            pkt::Tlp64 b = pkt::make(static_cast<pkt::Tag>(10));           // 10 without a page name: unknown too
            if (packet_behind_imu == 2) b.wire.type = static_cast<uint8_t>(abstractx::TlpType::Completion);
            send(b);
        }
    }
    if (mag_on && now % kMagUs == 0) {      // field points north (turned east by the declination) and down
        const Vec b = to_body(R, {std::cos(kDip) * std::cos(kDeclination), -std::cos(kDip) * std::sin(kDeclination), -std::sin(kDip)});
        pkt::Tlp64 t = pkt::make(pkt::kMag);
        const double f[3] = {b.x, b.y, b.z};
        for (int i = 0; i < 3; ++i) pkt::put_be16(t.wire.payload + 2 * i, s16(f[i] * kFieldCounts + noise(1.0)));
        send(t);
    }
    if (gps_on && now % kGpsUs == 0) {
        pkt::Tlp64 t = pkt::make(pkt::kGps);
        const double n = vel.x + noise(0.05), e = -vel.y + noise(0.05);
        const auto whole = [](double v) { return int32_t(std::lround(v)); };
        pkt::put_gps(t, {whole((kLat + pos.x / kEarthRadius * 180 / M_PI) * 1e7), whole((kLon - pos.y / (kEarthRadius * std::cos(kLat * M_PI / 180)) * 180 / M_PI) * 1e7),
                         whole((kAlt + pos.z + noise(0.15)) * 1000), whole(n * 1000), whole(e * 1000), whole((-vel.z + noise(0.05)) * 1000),
                         80, 90, 140, 14, static_cast<uint8_t>(gps_fix)});
        if (gps_repeat) t = last_gps;
        last_gps = t;
        send(t);
    }
    if (battery_on && now % kBatteryUs == 0) {                 // what the power board gives: 1/21 of the voltage, 7.5 mV per ampere
        pkt::Tlp64 t = pkt::make(pkt::kBattery);
        pkt::put<uint16_t>(t, 0, uint16_t(std::lround(volt * 1000 / 21)));
        pkt::put<uint16_t>(t, 2, uint16_t(std::lround(ampere * 7.5)));
        send(t);
    }
    if (rc_on && now % kRcUs == 0) {
        pkt::Tlp64 t = pkt::make(pkt::kRc);
        for (size_t i = 0; i < rc.size(); ++i) pkt::put_u16(t, i, rc[i]);
        send(t);
    }
}
}  // namespace sim

// ---- the simulated clock: time moves only when INAV or AbstractX waits ----
namespace {
// 250 us is the IMU's period; a flight that needs packets between two samples asks for less
const uint64_t kStepUs = std::getenv("INAV_SIM_TICK_US") ? std::strtoull(std::getenv("INAV_SIM_TICK_US"), nullptr, 10) : 250;
std::atomic<uint64_t> g_now{1'000'000};
bool g_running = false;                       // packets flow once the tasks run
const bool g_on = std::getenv("INAV_SIM") != nullptr;
const pthread_t g_thread = pthread_self();
// @impl [SPEC-IR-38] docs/SPECIFICATION.md: a flight to watch takes as long as a real one
const bool g_watched = std::getenv("INAV_SIM_REALTIME") != nullptr;
void keep_pace(uint64_t now_us) {
    using namespace std::chrono;
    static const auto start = steady_clock::now() - microseconds(now_us);
    if (now_us % 1000 == 0) std::this_thread::sleep_until(start + microseconds(now_us));
}
}  // namespace

extern "C" bool sim_enabled(void) { return g_on; }
extern "C" bool sim_on_flight_thread(void) { return pthread_equal(pthread_self(), g_thread) != 0; }
extern "C" uint64_t sim_now_us(void) { return g_now.load(std::memory_order_relaxed); }
extern "C" void sim_sleep_us(uint64_t us) {
    if (!g_running && flight::g_motor_sink == nullptr) {
        flight::g_motor_sink = [](const pkt::Tlp64& t) {
            for (size_t i = 0; i < 4; ++i) sim::g_world.command[i] = pkt::get<uint16_t>(t, 2 * i);
            sim::g_world.last_command_us = sim_now_us();
        };
    }
    const uint64_t end = us > 1'000'000'000 ? ~0ull : sim_now_us() + us;
    while (sim_now_us() < end) {
        const uint64_t tick = (sim_now_us() / kStepUs + 1) * kStepUs;
        if (tick > end) { g_now = end; return; }
        g_now = tick;
        if (g_watched) keep_pace(tick);
        sim::g_world.step(kStepUs * 1e-6, tick);
        if (g_running) {
            sim::g_world.send_due_packets(tick);
            if (sim::board::on()) sim::board::turn(tick);
            if (abstractx::Dispatcher::has_pending_resumes()) return;
        }
    }
}
void sim_run_packets() { g_running = true; }
// Linux gives the flight thread no time: the world goes on and packets pile up
void sim_stall_us(uint64_t us) {
    const uint64_t end = sim_now_us() + us;
    while (sim_now_us() < end) {
        const uint64_t tick = sim_now_us() + kStepUs;
        g_now = tick;
        sim::g_world.step(kStepUs * 1e-6, tick);
        sim::g_world.send_due_packets(tick);
        if (sim::board::on()) sim::board::turn(tick);
    }
}
