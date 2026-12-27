/*
 * Copyright (C) 2026 Tim Michals
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Position estimator, FlightEngine inputs and the SITL sensor packets:
 *  1. estimator: level at rest for 1 s, the height does not move
 *  2. estimator: level, 1.2 g for 1 s is a climb: a = 0.2 * 9.80665 = 1.96133 m/s^2 up,
 *     speed 1.961 m/s up, height 0.5 * a * t^2 = 0.981 m
 *  3. estimator: a barometer that reads the true height keeps the climb (no fight between the two)
 *  4. estimator: one far GPS fix is rejected; the same far place 10 times in a row is taken
 *     (the estimate was wrong), a jumping receiver is never taken
 *  5. FlightEngine: a GPS frame with 1.2 m accuracy and 7 satellites is accepted (gps_healthy);
 *     one without HDOP is not
 *  6. FlightEngine: 5 m/s on course 90 deg is 500 cm/s East and 0 North; course 180 deg is -500 North
 *  7. FlightEngine: IMU samples 2 ms apart are integrated with 2 ms: 500 samples of 1.2 g give
 *     1.961 m/s, not half of it
 * 12. FlightEngine without RC: attitude runs, not armed, motors 1000, gyro zero found
 * 13. FlightEngine: the IMU stops: motors stop, then disarmed; an RC packet with a bad pulse is refused
 * 14. FlightEngine: RC stops in flight: failsafe lands
 *  8. FlightEngine: armed in angle mode, with a 10 deg roll and a level target the rate setpoint is
 *     level gain 5 x (0 - 10) = -50 deg/s
 * 10. no barometer, accelerometer wrong by 0.005 g on every axis: GPS at 10 Hz keeps height, vertical and
 *     horizontal speed right for 60 s, at rest and in a 2 m/s climb; without the vertical part it drifts
 * 11. GPS stops: GPS and height are no longer healthy after 1.5 s, and are again with the next fixes
 *  9. simulator: the IMU packet read by ImuPcieDriver gives the simulator's own accel and gyro
 */
#undef NDEBUG
#include "flight_engine_template.hpp"
#include "abstractx/abstractx.hpp"
#include "gps_driver.hpp"
#include "hardware_simulator.hpp"
#include "pos_estimator.hpp"

#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <utility>

using namespace abstractx;
using namespace abstractx::flight;

namespace {

bool near(float got, float want, float tol) { return std::fabs(got - want) <= tol; }

struct NoTarget {};
using Engine = FlightEngine<NoTarget, drivers::ImuPcieDriver, drivers::BaroDriver, drivers::gps::GpsDriver, 4>;

Engine::TelemetryQueue g_telemetry;
SpscTlpRing<64> g_log;

// The chip's 14-byte burst: temperature, accel, gyro, big-endian (2048 LSB/g, 16.4 LSB per deg/s).
Tlp64 imu_tlp(float ax_g, float ay_g, float az_g, float gx_dps, uint64_t ts_ns) {
    Tlp64 t{};
    t.wire.type = static_cast<uint8_t>(TlpType::DmaStream);
    t.wire.channel = static_cast<uint8_t>(Channel::Telemetry);
    t.wire.tag = 1;
    t.wire.timestamp_ns = ts_ns;
    const int16_t raw[7] = {0,
                            static_cast<int16_t>(std::lround(ax_g * 2048.0f)),
                            static_cast<int16_t>(std::lround(ay_g * 2048.0f)),
                            static_cast<int16_t>(std::lround(az_g * 2048.0f)),
                            static_cast<int16_t>(std::lround(gx_dps * 16.4f)), 0, 0};
    for (size_t i = 0; i < 7; ++i) {
        t.wire.payload[i * 2] = static_cast<uint8_t>(static_cast<uint16_t>(raw[i]) >> 8);
        t.wire.payload[i * 2 + 1] = static_cast<uint8_t>(static_cast<uint16_t>(raw[i]) & 0xFFu);
    }
    return t;
}

// GPS stream frame (tag 2): itow, lat 1e-7 deg, lon 1e-7 deg, alt mm, speed mm/s, course 1e-5 deg,
// satellites, fix, accuracy in cm (bytes 32 and 34)
Tlp64 gps_tlp(int32_t lat, int32_t lon, int32_t speed_mm_s, int32_t course_1e5, uint8_t sats, uint16_t eph_cm) {
    Tlp64 t{};
    t.wire.type = static_cast<uint8_t>(TlpType::DmaStream);
    t.wire.channel = static_cast<uint8_t>(Channel::Telemetry);
    t.wire.tag = 2;
    const int32_t fields[6] = {0, lat, lon, 100000, speed_mm_s, course_1e5};
    std::memcpy(t.wire.payload, fields, sizeof(fields));
    t.wire.payload[24] = sats;
    t.wire.payload[25] = 3;
    std::memcpy(t.wire.payload + 32, &eph_cm, 2);
    std::memcpy(t.wire.payload + 34, &eph_cm, 2);
    return t;
}

// RC packet: sticks in the middle, angle mode
Tlp64 rc(uint16_t throttle, uint16_t arm_switch) {
    return drivers::rc::rc_to_tlp({1500, 1500, throttle, 1500, arm_switch, 1500});
}

// The flight loop is a task on AbstractX's runtime: a packet is queued, step() runs the loop on it.
void feed(const Tlp64& tlp) {
    assert(g_telemetry.try_push(tlp));
    (void)abstractx::step();
    assert(g_telemetry.empty() && "the flight loop took the packet");
    Tlp64 drop{};
    while (g_log.pop(drop)) {}
}

// Level at rest, 1 kHz, with a gyro that reads `gyro_dps`
void rest(uint64_t& ts, int ms, float gyro_dps = 0.0f) {
    for (int i = 0; i < ms; ++i) {
        ts += 1000000ULL;
        feed(imu_tlp(0.0f, 0.0f, 1.0f, gyro_dps, ts));
    }
}

void arm(uint64_t& ts) {
    feed(rc(1000, 1000));
    rest(ts, 2);
    feed(rc(1000, 1800));
    rest(ts, 2);
}

bool stopped(const Engine& e) {
    for (const uint16_t m : e.output().motors) if (m != 1000) return false;
    return true;
}

bool shows(const Engine& e, unsigned inav_bit) {
    return ((inav_arming_flags(e.output().arming_prevent_flags, e.output().armed) >> inav_bit) & 1u) != 0u;
}

} // namespace

// An argument runs one numbered case alone.
int main(int argc, char** argv) {
    const int only = (argc > 1) ? std::atoi(argv[1]) : 0;
    constexpr float dt = 0.001f;

    if (only == 0 || only == 1) {   // 1
        InavImu ahrs{};
        ahrs.reset();
        InertialPosEstimator est{};
        est.reset();
        for (int i = 0; i < 1000; ++i) est.predict_imu(Axis3f{0.0f, 0.0f, 1.0f}, ahrs, dt);
        assert(near(est.altitude_m(), 0.0f, 1e-3f) && near(est.state().vel_d_m_s, 0.0f, 1e-3f));
        std::puts("[+] 1 at rest the height stays");
    }
    if (only == 0 || only == 2) {   // 2
        InavImu ahrs{};
        ahrs.reset();
        InertialPosEstimator est{};
        est.reset();
        for (int i = 0; i < 1000; ++i) est.predict_imu(Axis3f{0.0f, 0.0f, 1.2f}, ahrs, dt);
        assert(near(est.state().vel_d_m_s, -1.96133f, 0.01f) && "1.2 g is a climb: Down speed is negative");
        assert(near(est.altitude_m(), 0.980665f, 0.01f));
        std::printf("[+] 2 1.2 g for 1 s: height %.3f m, Down speed %.3f m/s\n",
                    static_cast<double>(est.altitude_m()), static_cast<double>(est.state().vel_d_m_s));
    }
    if (only == 0 || only == 3) {   // 3
        InavImu ahrs{};
        ahrs.reset();
        InertialPosEstimator est{};
        est.reset();
        est.correct_baro(100.0f);   // ground reference
        const float a = 0.2f * 9.80665f;
        for (int i = 1; i <= 2000; ++i) {
            est.predict_imu(Axis3f{0.0f, 0.0f, 1.2f}, ahrs, dt);
            if (i % 20 == 0) {
                const float t = static_cast<float>(i) * dt;
                est.correct_baro(100.0f + 0.5f * a * t * t);
            }
        }
        // True height after 2 s: 3.923 m. INAV's barometer filter (1 Hz) and weights (0.35 per second) lag behind in a climb that gets
        // faster: its formulas, calculated apart from this code, give 3.642 m.
        assert(near(est.altitude_m(), 3.642f, 0.05f) && "height as INAV's formulas give it");
        assert(std::fabs(est.state().bias_acc_z) < 0.2f && "no accelerometer bias is learnt from a sign error");
        std::printf("[+] 3 climb with a true barometer: height %.3f m, z bias %.3f\n",
                    static_cast<double>(est.altitude_m()), static_cast<double>(est.state().bias_acc_z));
    }
    if (only == 0 || only == 4) {   // 4
        InertialPosEstimator est{};
        est.reset();
        const double lat0 = 37.0, lon0 = -122.0;
        const double far_lat = lat0 + 100.0 / 111194.9;   // 100 m north
        est.correct_gps(lat0, lon0, 0.0f, 0.0f, 0.0f, 1.0f, 10);   // origin
        est.correct_gps(lat0, lon0, 0.0f, 0.0f, 0.0f, 1.0f, 10);
        assert(est.state().gps_healthy && !est.state().gps_glitch_detected);

        est.correct_gps(far_lat, lon0, 0.0f, 0.0f, 0.0f, 1.0f, 10);
        assert(est.state().gps_glitch_detected && near(est.state().pos_n_m, 0.0f, 0.01f) && "one far fix is a glitch");
        est.correct_gps(lat0, lon0, 0.0f, 0.0f, 0.0f, 1.0f, 10);
        assert(!est.state().gps_glitch_detected);

        // a receiver that jumps between two far places is never taken
        for (int i = 0; i < 40; ++i) {
            const double lat = (i % 2 == 0) ? far_lat : lat0 - 100.0 / 111194.9;
            est.correct_gps(lat, lon0, 0.0f, 0.0f, 0.0f, 1.0f, 10);
            assert(est.state().gps_glitch_detected && near(est.state().pos_n_m, 0.0f, 0.01f));
        }
        // the same far place again and again: the estimate is what is wrong
        for (int i = 0; i < 9; ++i) {
            est.correct_gps(far_lat, lon0, 0.0f, 1.0f, 0.0f, 1.0f, 10);
            assert(est.state().gps_glitch_detected && near(est.state().pos_n_m, 0.0f, 0.01f));
        }
        est.correct_gps(far_lat, lon0, 0.0f, 1.0f, 0.0f, 1.0f, 10);
        assert(!est.state().gps_glitch_detected && est.state().gps_healthy);
        assert(near(est.state().pos_n_m, 100.0f, 0.5f) && near(est.state().vel_n_m_s, 1.0f, 1e-3f));
        std::puts("[+] 4 GPS glitch rejected; 10 consistent fixes re-seat the estimate");
    }
    if (only == 0 || only == 5) {   // 5
        NoTarget target{};
        drivers::gps::GpsDriver gps{};
        Engine engine{target, gps};
        auto task = engine.run_loop(g_telemetry, g_log);
        (void)task.resume();   // starts the never-run task once; step() does the rest
        feed(gps_tlp(370000000, -1220000000, 0, 0, 7, 0));
        feed(gps_tlp(370000000, -1220000000, 0, 0, 7, 0));
        assert(!engine.pos_estimator().state().gps_healthy && "a fix without an accuracy is not trusted");
        feed(gps_tlp(370000000, -1220000000, 0, 0, 7, 120));
        feed(gps_tlp(370000000, -1220000000, 0, 0, 7, 120));
        assert(gps.latest_sample().eph_cm == 120);
        assert(engine.pos_estimator().state().gps_healthy && "1.2 m accuracy with 7 satellites is accepted");
        engine.stop();
        std::puts("[+] 5 GPS accuracy reaches the estimator");
    }
    if (only == 0 || only == 6) {   // 6
        NoTarget target{};
        drivers::gps::GpsDriver gps{};
        Engine engine{target, gps};
        auto task = engine.run_loop(g_telemetry, g_log);
        (void)task.resume();   // starts the never-run task once; step() does the rest
        feed(gps_tlp(370000000, -1220000000, 5000, 9000000, 7, 120));
        assert(gps.latest_sample().vel_e_cms == 500 && gps.latest_sample().vel_n_cms == 0 && "course 90 deg is East");
        feed(gps_tlp(370000000, -1220000000, 5000, 18000000, 7, 120));
        assert(gps.latest_sample().vel_n_cms == -500 && std::abs(gps.latest_sample().vel_e_cms) <= 1 && "course 180 deg is South");
        engine.stop();
        std::puts("[+] 6 ground speed is split by the course");
    }
    if (only == 0 || only == 7) {   // 7
        NoTarget target{};
        drivers::gps::GpsDriver gps{};
        Engine engine{target, gps};
        auto task = engine.run_loop(g_telemetry, g_log);
        (void)task.resume();   // starts the never-run task once; step() does the rest
        uint64_t ts = 1000000000ULL;
        feed(imu_tlp(0.0f, 0.0f, 1.0f, 0.0f, ts));   // the first sample has no interval yet
        for (int i = 0; i < 500; ++i) {
            ts += 2000000ULL;
            feed(imu_tlp(0.0f, 0.0f, 1.2f, 0.0f, ts));
        }
        assert(engine.loop_time_us() == 2000u && "the filters get the measured sample time");
        // 500 samples x 2 ms = 1 s of 1.96133 m/s^2
        const float speed = std::fabs(engine.pos_estimator().state().vel_d_m_s);
        assert(near(speed, 1.9613f, 0.03f) && "the step is the 2 ms between the samples");
        engine.stop();
        std::printf("[+] 7 samples 2 ms apart: speed %.3f m/s after 1 s of 0.2 g\n", static_cast<double>(speed));
    }
    if (only == 0 || only == 8) {   // 8
        NoTarget target{};
        drivers::gps::GpsDriver gps{};
        Engine engine{target, gps};
        auto task = engine.run_loop(g_telemetry, g_log);
        (void)task.resume();   // starts the never-run task once; step() does the rest
        uint64_t ts = 1000000000ULL;
        rest(ts, 2400);   // loop time and gyro zero
        arm(ts);
        // roll at 100 deg/s for 100 ms, then hold 10 deg with a matching gravity vector
        for (int i = 0; i < 100; ++i) {
            ts += 1000000ULL;
            if (i % 20 == 0) feed(rc(1400, 1800));
            feed(imu_tlp(0.0f, 0.0f, 1.0f, 100.0f, ts));
        }
        const float s10 = std::sin(10.0f * 0.0174532925f), c10 = std::cos(10.0f * 0.0174532925f);
        for (int i = 0; i < 200; ++i) {
            ts += 1000000ULL;
            if (i % 20 == 0) feed(rc(1400, 1800));
            feed(imu_tlp(0.0f, s10, c10, 0.0f, ts));
        }
        const float roll = engine.ahrs_imu().angles().roll_deg;
        assert(std::fabs(roll) > 8.0f && std::fabs(roll) < 12.0f && "the attitude estimate shows the 10 deg roll");
        assert(engine.output().armed);   // angle mode, sticks in the middle: the target is level
        const float want = 5.0f * (0.0f - roll);
        assert(near(engine.last_rate_setpoint().roll, want, 0.5f) && "rate setpoint = 5 x (target - attitude)");
        assert(near(engine.last_rate_setpoint().pitch, 0.0f, 2.0f));
        engine.stop();
        std::printf("[+] 8 roll %.2f deg, level target: rate setpoint %.1f deg/s\n", static_cast<double>(roll),
                    static_cast<double>(engine.last_rate_setpoint().roll));
    }
    if (only == 0 || only == 9) {   // 9
        sitl::HardwareSimulator sim{};
        SpscTlpRing<64> ring{};
        sim.set_motor(0, 1400);
        sim.set_motor(1, 1400);
        sim.set_motor(2, 1600);   // rear left and front left faster: +roll
        sim.set_motor(3, 1600);
        drivers::ImuSample imu{};
        bool have_imu = false;
        for (int i = 0; i < 100; ++i) {
            sim.step(1000, ring);
            Tlp64 t{};
            while (ring.pop(t)) {
                imu = drivers::ImuPcieDriver::parse_tlp(t);
                have_imu = true;
            }
        }
        assert(have_imu);
        const float roll = sim.roll_deg();
        assert(roll > 1.0f && "the simulated vehicle rolled");
        const float c = std::cos(roll * 0.0174532925f), s = std::sin(roll * 0.0174532925f);
        assert(near(imu.accel_g[0], 0.0f, 0.002f) && near(imu.accel_g[1], s, 0.002f) && near(imu.accel_g[2], c, 0.002f));
        assert(imu.gyro_deg_s[0] > 10.0f && near(imu.gyro_deg_s[1], 0.0f, 0.1f) && near(imu.gyro_deg_s[2], 0.0f, 0.1f));
        assert(near(imu.temperature_c, 25.0f, 0.01f));
        std::printf("[+] 9 simulator IMU packet: accel (%.3f, %.3f, %.3f) g, roll rate %.1f deg/s\n",
                    static_cast<double>(imu.accel_g[0]), static_cast<double>(imu.accel_g[1]),
                    static_cast<double>(imu.accel_g[2]), static_cast<double>(imu.gyro_deg_s[0]));
    }
    if (only == 0 || only == 10) {
        const auto fly = [](float climb_m_s, bool use_height) {
            InertialPosEstimator est{};
            InavImu ahrs{};
            float height = 0.0f;
            for (int ms = 0; ms < 60000; ++ms) {
                if (ms % 100 == 0) {
                    est.correct_gps(37.0, -122.0, 200.0f + height, 0.0f, 0.0f, 1.0f, 10);
                    if (use_height) est.correct_gps_height(200.0f + height, -climb_m_s, 1.5f);
                }
                est.predict_imu(Axis3f{0.005f, 0.005f, 1.005f}, ahrs, 0.001f);
                height += climb_m_s * 0.001f;
            }
            return std::pair{est.state(), height};
        };
        for (const float climb : {0.0f, 2.0f}) {
            const auto [st, height] = fly(climb, true);
            std::printf("    climb %.0f m/s: height error %.2f m, speed error %.2f m/s\n", static_cast<double>(climb),
                        static_cast<double>(-st.pos_d_m - height), static_cast<double>(-st.vel_d_m_s - climb));
            assert(st.height_healthy && !st.baro_healthy);
            assert(near(-st.pos_d_m, height, 1.0f) && near(st.vel_d_m_s, -climb, 0.2f));
            assert(near(st.vel_n_m_s, 0.0f, 0.1f) && near(st.vel_e_m_s, 0.0f, 0.1f) && "horizontal");
            assert(st.bias_acc_z < 0.0f && st.bias_acc_x > 0.0f && "the bias goes against the accelerometer error");
        }
        const auto [st, height] = fly(0.0f, false);
        assert(!st.height_healthy && std::fabs(st.pos_d_m - height) > 50.0f);
        std::puts("[+] 10 no barometer: GPS keeps height and speed right for 60 s");
    }
    if (only == 0 || only == 11) {
        InertialPosEstimator est{};
        InavImu ahrs{};
        const auto run = [&](int ms, bool gps) {
            for (int i = 0; i < ms; ++i) {
                if (gps && i % 100 == 0) {
                    est.correct_gps(37.0, -122.0, 200.0f, 0.0f, 0.0f, 1.0f, 10);
                    est.correct_gps_height(200.0f, 0.0f, 1.5f);
                }
                est.predict_imu(Axis3f{0.0f, 0.0f, 1.0f}, ahrs, 0.001f);
            }
        };
        run(1000, false);
        assert(!est.state().height_healthy && !est.state().gps_healthy);
        run(1000, true);
        assert(est.state().height_healthy && est.state().gps_healthy);
        run(1300, false);
        assert(est.state().height_healthy);
        run(300, false);
        assert(!est.state().height_healthy && !est.state().gps_healthy && "a silent receiver is not healthy");
        run(300, true);
        assert(est.state().height_healthy);
        std::puts("[+] 11 GPS stops: not healthy after 1.5 s, healthy again when it is back");
    }
    if (only == 0 || only == 12) {
        NoTarget target{};
        drivers::gps::GpsDriver gps{};
        Engine engine{target, gps};
        auto task = engine.run_loop(g_telemetry, g_log);
        (void)task.resume();
        assert(shows(engine, 15) && shows(engine, 18) && stopped(engine) && "before the first sample: no IMU, no RC");
        uint64_t ts = 1000000000ULL;
        rest(ts, 1000, 2.0f);
        assert(shows(engine, 9) && engine.gyro_dps().roll == 0.0f && "calibrating");
        feed(rc(1000, 1000));
        rest(ts, 2, 2.0f);
        feed(rc(1000, 1800));
        rest(ts, 2, 2.0f);
        assert(!engine.output().armed && shows(engine, 14) && "an arm switch during calibration is refused");
        rest(ts, 1600, 2.0f);
        assert(!shows(engine, 9) && shows(engine, 18) && !shows(engine, 15) && "no RC is the one reason left");
        assert(!engine.output().armed && stopped(engine) && near(engine.gyro_dps().roll, 0.0f, 0.1f) && "gyro zero removed");
        assert(near(engine.ahrs_imu().angles().roll_deg, 0.0f, 0.5f) && "sensors and attitude run without RC");
        engine.stop();
        std::puts("[+] 12 no RC: everything runs, not armed, motors 1000; gyro zero of 2 deg/s removed");
    }
    if (only == 0 || only == 13) {
        NoTarget target{};
        drivers::gps::GpsDriver gps{};
        Engine engine{target, gps};
        auto task = engine.run_loop(g_telemetry, g_log);
        (void)task.resume();
        auto watch = engine.watch_imu();
        (void)watch.resume();
        uint64_t ts = 1000000000ULL;
        rest(ts, 2400);
        arm(ts);
        assert(engine.output().armed);
        feed(rc(1500, 1800));
        rest(ts, 5);
        assert(!stopped(engine));
        auto bad = rc(1100, 1800);
        bad.wire.payload[8] = 0;   // the arm channel has no pulse
        bad.wire.payload[9] = 0;
        feed(bad);
        rest(ts, 2);
        assert(engine.rc_channels()[2] == 1500 && engine.output().armed && "a packet with a bad pulse changes nothing");

        const auto wait_ms = [](uint32_t ms) {
            auto& timer = hal::get_timer_driver();
            const uint64_t end = timer.get_time_us() + ms * 1000ull;
            while (timer.get_time_us() < end) (void)abstractx::step();
        };
        wait_ms(60);
        assert(stopped(engine) && shows(engine, 2) && "60 ms without a sample: motors stop, still armed");
        feed(rc(1500, 1800));
        rest(ts, 2);
        assert(!stopped(engine) && "samples are back");
        wait_ms(350);
        assert(stopped(engine) && !engine.output().armed && shows(engine, 15));
        feed(rc(1500, 1800));
        rest(ts, 5);
        assert(stopped(engine) && !engine.output().armed && "disarmed until the switch goes low and high");
        engine.stop();
        wait_ms(20);   // the watchdog ends
        std::puts("[+] 13 IMU stops: motors stop, then disarmed; a bad RC packet is refused");
    }
    if (only == 0 || only == 14) {
        NoTarget target{};
        drivers::gps::GpsDriver gps{};
        Engine engine{target, gps};
        auto task = engine.run_loop(g_telemetry, g_log);
        (void)task.resume();
        uint64_t ts = 1000000000ULL;
        rest(ts, 2400);
        arm(ts);
        feed(rc(1500, 1800));
        rest(ts, 290);
        assert(engine.output().armed && engine.output().failsafe == FailsafeState::Idle);
        rest(ts, 1100);
        assert(engine.output().failsafe == FailsafeState::Stage2Land && engine.output().armed && "RC gone in flight: failsafe lands");
        engine.stop();
        std::puts("[+] 14 RC stops in flight: failsafe lands");
    }
    std::puts("test_estimator_engine: PASS");
    return 0;
}
