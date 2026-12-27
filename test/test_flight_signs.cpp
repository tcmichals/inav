/*
 * Copyright (C) 2026 Tim Michals
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Signs and frames, from the stick to the vehicle. Body: x forward, y left, z up. Roll + is right side
 * down, pitch + is nose down, gyro z + turns left; heading grows clockwise (to the right).
 * Motors: 0 rear right, 1 front right, 2 rear left, 3 front left; 0 and 3 turn clockwise (INAV, props in).
 *  1. simulator: faster left motors roll right, faster rear motors pitch the nose down, faster clockwise
 *     motors turn it left, which lowers the heading
 *  2. simulator, estimator and angle mode together: a stick pulse tilts the right way and levels again
 *  3. FlightEngine: armed, a turn at 20 deg roll is not taken for level flight within a second
 *  4. at rest at any tilt and heading the force in the earth frame is 1 g up; body to earth and back
 *  5. a compass gives the true heading in all four quadrants, tilted too; so does the course (fixed wing)
 *  6. mixer: yaw as INAV: negated for motors, not for servos
 *  7. yaw stick right turns right, in rate and in angle mode
 *  8. navigation: the tilt points at the target for every heading, and stays within the limit
 *  9. return to home, flown in the simulator: arrives from 4 sides at 4 headings
 */
#undef NDEBUG
#include "flight_engine_template.hpp"
#include "abstractx/abstractx.hpp"
#include "ekf3.hpp"
#include "gps_driver.hpp"
#include "hardware_simulator.hpp"

#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

using namespace abstractx;
using namespace abstractx::flight;

namespace {

constexpr float kRad = 0.017453292519943295f;

bool near(float got, float want, float tol) { return std::fabs(got - want) <= tol; }

float heading_error(float a, float b) { return std::fabs(std::remainder(a - b, 360.0f)); }

using Ring = SpscTlpRing<64>;

drivers::ImuSample sim_step(sitl::HardwareSimulator& sim, Ring& ring) {
    sim.step(1000, ring);
    Tlp64 t{};
    drivers::ImuSample imu{};
    bool got = false;
    while (ring.pop(t)) {
        imu = drivers::ImuPcieDriver::parse_tlp(t);
        got = true;
    }
    assert(got);
    return imu;
}

struct NoTarget {};
using Engine = FlightEngine<NoTarget, drivers::ImuPcieDriver, drivers::BaroDriver, drivers::gps::GpsDriver, 4>;
Engine::TelemetryQueue g_telemetry;
Ring g_log;

void feed(const Tlp64& tlp) {
    assert(g_telemetry.try_push(tlp));
    (void)abstractx::step();
    assert(g_telemetry.empty());
    Tlp64 drop{};
    while (g_log.pop(drop)) {}
}

// The chip's burst: temperature, accel (2048 LSB/g), gyro (16.4 LSB per deg/s), big-endian
void feed_imu(uint64_t& ts, float az_g, float gx_dps) {
    ts += 1000000ULL;
    Tlp64 t{};
    t.wire.type = static_cast<uint8_t>(TlpType::DmaStream);
    t.wire.channel = static_cast<uint8_t>(Channel::Telemetry);
    t.wire.tag = 1;
    t.wire.timestamp_ns = ts;
    const int16_t raw[7] = {0, 0, 0, static_cast<int16_t>(std::lround(az_g * 2048.0f)),
                            static_cast<int16_t>(std::lround(gx_dps * 16.4f)), 0, 0};
    for (size_t i = 0; i < 7; ++i) {
        t.wire.payload[i * 2] = static_cast<uint8_t>(static_cast<uint16_t>(raw[i]) >> 8);
        t.wire.payload[i * 2 + 1] = static_cast<uint8_t>(static_cast<uint16_t>(raw[i]) & 0xFFu);
    }
    feed(t);
}

Tlp64 rc(uint16_t throttle, uint16_t arm_switch) {
    return drivers::rc::rc_to_tlp({1500, 1500, throttle, 1500, arm_switch, 1500});
}

// Level, then turned to `heading` and tilted with the gyro alone (a rate of 100 deg/s, no accelerometer)
InavImu placed(float heading, float roll, float pitch) {
    InavImu a{};
    const auto turn = [&a](Vector3f axis, float deg) {
        for (int i = 0; i < 1000; ++i) {
            const float rate = deg;   // deg/s for 1 s
            (void)a.update(Vector3f{}, Vector3f{axis.x * rate, axis.y * rate, axis.z * rate}, 0.001f);
        }
    };
    turn(Vector3f{0.0f, 0.0f, 1.0f}, -std::remainder(heading, 360.0f));
    turn(Vector3f{0.0f, 1.0f, 0.0f}, pitch);
    turn(Vector3f{1.0f, 0.0f, 0.0f}, roll);
    return a;
}

// Up, seen from the body: what the accelerometer reads at rest
Vector3f up_in_body(float roll, float pitch) {
    const float sr = std::sin(roll * kRad), cr = std::cos(roll * kRad);
    const float sp = std::sin(pitch * kRad), cp = std::cos(pitch * kRad);
    return Vector3f{-sp, sr * cp, cr * cp};
}

// The simulator with FlightControl on true attitude, and the horizontal movement the simulator does not have
struct Vehicle {
    sitl::HardwareSimulator sim{};
    Ring ring{};
    FlightControl control{};
    ControlInput in{};
    ControlOutput out{};
    float n{0.0f}, e{0.0f}, vn{0.0f}, ve{0.0f};

    Vehicle() {
        sim.handle_mem_write(bar::ImuBase + reg::imu::Control, 1u);
        in.rc = {1500, 1500, 1000, 1500, 1000, 1500, 1000, 1000, 1000, 1000, 1000, 1000, 1000, 1000, 1000, 1000};
        in.rc_fresh = in.gps_healthy = in.height_ok = true;
        in.dt_s = 0.001f;
    }

    void run(int ms) {
        for (int i = 0; i < ms; ++i) {
            const auto imu = sim_step(sim, ring);
            const float h = sim.yaw_deg() * kRad;
            float thrust = 0.0f;
            for (const uint16_t m : out.motors) thrust += static_cast<float>(m - 1000) * 0.001f * 0.25f * 19.62f;
            const float fwd = thrust * std::sin(sim.pitch_deg() * kRad);
            const float right = thrust * std::sin(sim.roll_deg() * kRad) * std::cos(sim.pitch_deg() * kRad);
            if (sim.altitude_m() > 0.0f) {
                vn += (fwd * std::cos(h) - right * std::sin(h) - 0.1f * vn) * 0.001f;
                ve += (fwd * std::sin(h) + right * std::cos(h) - 0.1f * ve) * 0.001f;
                n += vn * 0.001f;
                e += ve * 0.001f;
            }
            in.now_ns += 1000000ULL;
            in.attitude.roll_deg = sim.roll_deg();
            in.attitude.pitch_deg = sim.pitch_deg();
            in.attitude.yaw_deg = sim.yaw_deg();
            in.gyro_dps = Axis3f{imu.gyro_deg_s[0], imu.gyro_deg_s[1], imu.gyro_deg_s[2]};
            in.pos_ned_m = {n, e, -sim.altitude_m()};
            in.vel_ned_m_s = {vn, ve, -sim.vario_m_s()};
            out = control.step(in);
            for (size_t m = 0; m < 4; ++m) sim.set_motor(m, out.motors[m]);
        }
    }

    void take_off() {
        run(10);
        in.rc[4] = 1800;
        run(10);
        assert(out.armed);
        in.rc[2] = 1650;
        run(9000);
        in.rc[2] = 1500;
        run(500);
        assert(sim.altitude_m() > 60.0f && std::fabs(sim.roll_deg()) < 1.0f && std::fabs(sim.pitch_deg()) < 1.0f);
    }
};

} // namespace

int main(int argc, char** argv) {
    const int only = argc > 1 ? std::atoi(argv[1]) : 0;
    const auto run = [only](int n) { return only == 0 || only == n; };

    if (run(1)) {
        const auto fly = [](std::array<uint16_t, 4> motors) {
            sitl::HardwareSimulator sim{};
            Ring ring{};
            sim.handle_mem_write(bar::ImuBase + reg::imu::Control, 1u);
            for (size_t m = 0; m < 4; ++m) sim.set_motor(m, motors[m]);
            drivers::ImuSample imu{};
            for (int i = 0; i < 100; ++i) imu = sim_step(sim, ring);
            return std::pair{imu, sim};
        };
        const auto [r, rs] = fly({1400, 1400, 1600, 1600});
        assert(r.gyro_deg_s[0] > 10.0f && rs.roll_deg() > 1.0f && "left motors faster: rolls right");
        const auto [p, ps] = fly({1600, 1400, 1600, 1400});
        assert(p.gyro_deg_s[1] > 10.0f && ps.pitch_deg() > 1.0f && "rear motors faster: nose down");
        const auto [y, ys] = fly({1600, 1400, 1400, 1600});
        assert(y.gyro_deg_s[2] > 5.0f && std::remainder(ys.yaw_deg(), 360.0f) < 0.0f && "clockwise motors faster: turns left");
        std::puts("[+] 1 simulator torque signs");
    }
    if (run(2)) {
        for (const size_t axis : {size_t{0}, size_t{1}}) {
            sitl::HardwareSimulator sim{};
            Ring ring{};
            sim.handle_mem_write(bar::ImuBase + reg::imu::Control, 1u);
            Ekf3Filter ekf{};
            FlightControl control{};
            ControlInput in{};
            in.rc = {1500, 1500, 1000, 1500, 1000, 1500};
            in.rc_fresh = in.gps_healthy = in.height_ok = true;
            float peak = 0.0f;
            for (int i = 0; i < 8000; ++i) {
                const auto imu = sim_step(sim, ring);
                ekf.predict_imu(imu);
                if (i == 1000) in.rc[4] = 1800;
                if (i == 1500) in.rc[2] = 1600;
                in.rc[axis] = (i >= 4000 && i < 4300) ? 1700 : 1500;
                in.now_ns += 1000000ULL;
                in.attitude = ekf.state().attitude;
                in.gyro_dps = Axis3f{imu.gyro_deg_s[0], imu.gyro_deg_s[1], imu.gyro_deg_s[2]};
                const ControlOutput out = control.step(in);
                ekf.set_armed_state(out.armed);
                for (size_t m = 0; m < 4; ++m) sim.set_motor(m, out.motors[m]);
                const float tilt = axis == 0 ? sim.roll_deg() : sim.pitch_deg();
                if (std::fabs(tilt) > std::fabs(peak)) peak = tilt;
                assert(std::fabs(sim.roll_deg()) < 40.0f && std::fabs(sim.pitch_deg()) < 40.0f && "it does not flip");
            }
            assert(peak > 5.0f && "the tilt follows the stick");
            assert(std::fabs(sim.roll_deg()) < 1.0f && std::fabs(sim.pitch_deg()) < 1.0f && "level again");
            std::printf("[+] 2 %s stick pulse: %.1f deg, then level\n", axis == 0 ? "roll" : "pitch", static_cast<double>(peak));
        }
    }
    if (run(3)) {
        NoTarget target{};
        drivers::gps::GpsDriver gps{};
        Engine engine{target, gps};
        auto task = engine.run_loop(g_telemetry, g_log);
        (void)task.resume();
        uint64_t ts = 1000000000ULL;
        for (int i = 0; i < 2400; ++i) feed_imu(ts, 1.0f, 0.0f);   // loop time and gyro zero
        feed(rc(1000, 1000));
        feed_imu(ts, 1.0f, 0.0f);
        feed(rc(1000, 1800));
        feed_imu(ts, 1.0f, 0.0f);
        assert(engine.output().armed);
        for (int i = 0; i < 1200; ++i) {   // 20 deg in 0.2 s, then 1 s of coordinated turn: 1 g along body z
            if (i % 100 == 0) feed(rc(1400, 1800));
            feed_imu(ts, 1.0f, i < 200 ? 100.0f : 0.0f);
        }
        const float roll = engine.ahrs_imu().angles().roll_deg;
        std::printf("    true roll 20 deg, estimate after 1 s: %.1f deg\n", static_cast<double>(roll));
        assert(engine.output().armed && roll > 15.0f && "armed: INAV's normal gain, not the start-up gain");
        engine.stop();
        std::puts("[+] 3 the start-up gain ends with arming");
    }
    if (run(4)) {
        for (const float heading : {0.0f, 60.0f, 135.0f, 225.0f, 315.0f}) {
            for (const auto& [roll, pitch] : {std::pair{0.0f, 0.0f}, {10.0f, 0.0f}, {0.0f, 10.0f}, {-15.0f, 20.0f}}) {
                const InavImu a = placed(heading, roll, pitch);
                assert(heading_error(a.angles().yaw_deg, heading) < 0.5f);
                const Vector3f f = up_in_body(a.angles().roll_deg, a.angles().pitch_deg);
                const Axis3f up = a.rotate_body_to_earth(Axis3f{f.x, f.y, f.z});
                assert(near(up.roll, 0.0f, 0.005f) && near(up.pitch, 0.0f, 0.005f) && near(up.yaw, 1.0f, 0.005f));
                const Axis3f back = a.rotate_earth_to_body(up);
                assert(near(back.roll, f.x, 0.005f) && near(back.pitch, f.y, 0.005f) && near(back.yaw, f.z, 0.005f));
            }
            const InavImu level = placed(heading, 0.0f, 0.0f);
            const Axis3f nose = level.rotate_body_to_earth(Axis3f{1.0f, 0.0f, 0.0f});
            assert(near(nose.roll, std::cos(heading * kRad), 0.01f) && near(nose.pitch, std::sin(heading * kRad), 0.01f));
        }
        std::puts("[+] 4 body to earth at 5 headings and 4 tilts");
    }
    if (run(5)) {
        for (const float heading : {45.0f, 135.0f, 225.0f, 315.0f}) {
            for (const auto& [roll, pitch] : {std::pair{0.0f, 0.0f}, {10.0f, -10.0f}}) {
                // North and 60 deg down, seen from the body
                const InavImu truth = placed(heading, roll, pitch);
                const Axis3f m = truth.rotate_earth_to_body(Axis3f{512.0f, 0.0f, -887.0f});
                const Vector3f mag{m.roll, m.pitch, m.yaw};
                InavImu a{};
                for (int i = 0; i < 30000; ++i) {
                    (void)a.update(up_in_body(truth.angles().roll_deg, truth.angles().pitch_deg), Vector3f{}, 0.001f, &mag);
                }
                assert(heading_error(a.angles().yaw_deg, heading) < 1.0f && "compass heading");
            }
            InavImuConfig wing{};
            wing.is_multirotor = false;
            InavImu a{wing};
            const Vector3f course{-std::cos(heading * kRad), std::sin(heading * kRad), 0.0f};   // INAV's vCOG
            for (int i = 0; i < 30000; ++i) (void)a.update(Vector3f{0.0f, 0.0f, 1.0f}, Vector3f{}, 0.001f, nullptr, &course);
            assert(heading_error(a.angles().yaw_deg, heading) < 1.0f && "course heading");
        }
        std::puts("[+] 5 compass and course heading in four quadrants");
    }
    if (run(6)) {
        PidState pid{};
        pid.total_out = Axis3f{0.0f, 0.0f, 0.1f};   // turn left
        const auto quad = Mixer<4>{presets::QuadX}.mix(0.5f, pid);
        assert(quad[0] > 1590 && quad[3] > 1590 && quad[1] < 1410 && quad[2] < 1410 && "the clockwise motors speed up");
        const auto out = Mixer<4>{presets::QuadX_PropsOut}.mix(0.5f, pid);
        assert(out[0] < 1410 && out[3] < 1410 && out[1] > 1590 && out[2] > 1590);
        const auto wing = Mixer<4>{presets::AirplaneStandard}.mix(0.5f, pid);
        assert(near(static_cast<float>(wing[0]), 1500.0f, 1.0f) && near(static_cast<float>(wing[3]), 1100.0f, 1.0f) && "a servo is not negated");
        std::puts("[+] 6 mixer yaw sign as INAV");
    }
    if (run(7)) {
        for (const uint16_t mode : {uint16_t{1000}, uint16_t{1500}}) {
            Vehicle v{};
            v.in.rc[5] = mode;
            v.take_off();
            const float before = v.sim.yaw_deg();
            v.in.rc[3] = 1600;
            v.run(500);
            const float turned = std::remainder(v.sim.yaw_deg() - before, 360.0f);
            assert(v.out.rate_setpoint_dps.yaw < -10.0f && turned > 5.0f && turned < 60.0f && "right stick, right turn");
            v.in.rc[3] = 1500;
            v.run(1000);
            assert(std::fabs(v.in.gyro_dps.yaw) < 2.0f && "the turn ends with the stick");
            std::printf("[+] 7 yaw stick right, %s mode: %+.1f deg\n", mode < 1300 ? "rate" : "angle", static_cast<double>(turned));
        }
    }
    if (run(8)) {
        for (int bearing = 0; bearing < 360; bearing += 45) {
            for (int heading = 0; heading < 360; heading += 45) {
                NavigationEngine nav{};
                NavState s{};
                const float b = static_cast<float>(bearing) * kRad;
                s.pos_x_m = -50.0f * std::cos(b);   // home is on this bearing
                s.pos_y_m = -50.0f * std::sin(b);
                s.pos_z_m = -30.0f;
                s.home_set = true;
                s.mode = NavMode::ReturnToHome;
                s.yaw_deg = static_cast<float>(heading);
                const NavCommand cmd = nav.update(s, 0.01f);
                const float rel = static_cast<float>(bearing - heading) * kRad;   // home, seen from the nose, + is right
                const float limit = nav.get_config().max_tilt_angle_deg;
                assert(std::fabs(cmd.target_pitch_deg) <= limit && std::fabs(cmd.target_roll_deg) <= limit);
                assert(cmd.target_pitch_deg * std::cos(rel) + cmd.target_roll_deg * std::sin(rel) > 10.0f && "towards home");
                assert(std::fabs(cmd.target_roll_deg * std::cos(rel) - cmd.target_pitch_deg * std::sin(rel)) < 0.01f + limit * 0.01f);
            }
        }
        std::puts("[+] 8 tilt towards home for 8 bearings and 8 headings");
    }
    if (run(9)) {
        for (const float heading : {0.0f, 90.0f, 180.0f, 270.0f}) {
            for (const auto& [n0, e0] : {std::pair{60.0f, 0.0f}, {-60.0f, 0.0f}, {0.0f, 60.0f}, {0.0f, -60.0f}}) {
                Vehicle v{};
                v.take_off();
                v.in.rc[3] = 1650;   // turn right to the heading
                for (int i = 0; i < 20000 && heading != 0.0f && heading_error(v.sim.yaw_deg(), heading) > 2.0f; ++i) v.run(1);
                v.in.rc[3] = 1500;
                v.run(500);
                v.n = n0;
                v.e = e0;
                v.vn = v.ve = 0.0f;
                v.in.rc[5] = 1900;
                float farthest = 0.0f;
                for (int i = 0; i < 40; ++i) {
                    v.run(1000);
                    farthest = std::max(farthest, std::hypot(v.n, v.e));
                }
                assert(v.out.nav_mode == NavMode::ReturnToHome);
                assert(farthest < 61.0f && std::hypot(v.n, v.e) < 5.0f && "home, and never farther away than at the start");
            }
        }
        std::puts("[+] 9 return to home arrives from 4 sides at 4 headings");
    }
    return 0;
}
