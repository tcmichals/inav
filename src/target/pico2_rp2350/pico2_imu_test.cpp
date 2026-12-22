/*
 * Copyright (C) 2026 Tim Michals
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * `tcmichals/inav` - Dedicated ICM-42688-P IMU Bench Diagnostic for Pico 2 W
 *
 * Hardware Wiring:
 *   - GPIO 10 (Pin 14) -> SPI1 SCK
 *   - GPIO 11 (Pin 15) -> SPI1 MOSI / SDI
 *   - GPIO 12 (Pin 16) -> SPI1 MISO / SDO
 *   - GPIO 13 (Pin 17) -> IMU CS
 *   - GPIO 14 (Pin 19) -> IMU INT1 / DRDY
 *   - 3V3     (Pin 36) -> VDD / VDDIO (3.3V)
 *   - GND     (Pin 38) -> GND
 *
 * Diagnostic Output:
 *   - the stdio UART of AbstractX's Pico target: UART1, TX GP8 (pin 11), RX GP9 (pin 12), 115200 8N1
 */

#include "pico/stdlib.h"
#include "pico2_abstractx.hpp"
#include "icm42688p.hpp"
#include "config_registry.hpp"
#include <cstdio>
#include <cmath>
#include <variant>

using namespace abstractx;
using drivers::imu::Icm42688p;

namespace {

constexpr uint32_t kImuTimeoutUs = 500'000u;   // a missing chip or a dead bus ends the wait

void halt(const char* why) {
    printf("%s\n", why);
    while (true) { ::sleep_ms(1000); }
}

// The bench run, a task on AbstractX's runtime: INAV's one ICM-42688-P driver on the SPI bridge,
// then the DRDY stream (one DMA_STREAM TLP per INT1 edge).
coro::Task<void> bench_task(const SensorConfig& sc) {
    const target::common::ImuBoard board = target::common::imu_board(sc);
    Icm42688p imu_driver{target::pico2::g_io, board.dev, target::common::imu_config(sc)};

    // Asynchronous initialisation (WHO_AM_I, soft reset, AAF filters), bounded by a timeout
    printf("[INFO] Probing ICM-42688-P WHO_AM_I register (0x75)...\n");
    const auto init = co_await coro::with_timeout(imu_driver.init_async(), abstractx::hal::get_timer_driver(), kImuTimeoutUs);
    const auto* init_result = std::get_if<0>(&init);
    if (init_result == nullptr || *init_result != drivers::imu::ImuInitResult::Ok) {
        printf("[FAIL] ICM-42688-P Initialisation failed (%s)! Check wiring & 3.3V power.\n",
               init_result == nullptr ? "no answer" : "wrong WHO_AM_I or bus error");
        co_return;
    }
    printf("[PASS] ICM-42688-P Detected & Initialised (WHO_AM_I = 0x47, AAF Filters Active)\n");

    const auto armed = co_await coro::with_timeout(imu_driver.arm_drdy_stream(board.drdy), abstractx::hal::get_timer_driver(),
                                                   kImuTimeoutUs);
    const auto* armed_ok = std::get_if<0>(&armed);
    if (armed_ok == nullptr || !*armed_ok) {
        printf("[FAIL] DRDY stream not armed (auto channel %u, GP%u)\n", board.drdy.auto_channel,
               board.drdy.trigger_pin);
        co_return;
    }

    // Zero-motion gyro calibration (1000 samples)
    printf("[INFO] Quadcopter must remain stationary. Calibrating gyro bias (1000 samples)...\n");
    float bias_x = 0.0f, bias_y = 0.0f, bias_z = 0.0f;
    for (uint32_t n = 0u; n < 1000u; ++n) {
        const Tlp64 tlp = co_await target::pico2::g_io.async_await_stream(Channel::Telemetry);
        const auto sample = Icm42688p::parse_sample(tlp);
        bias_x += sample.gyro_deg_s[0];
        bias_y += sample.gyro_deg_s[1];
        bias_z += sample.gyro_deg_s[2];
    }
    bias_x /= 1000.0f;
    bias_y /= 1000.0f;
    bias_z /= 1000.0f;

    printf("[PASS] Gyro Zero-Motion Bias: X=%+0.3f, Y=%+0.3f, Z=%+0.3f deg/s\n", bias_x, bias_y, bias_z);
    printf("------------------------------------------------------------\n");
    printf(" LIVE SENSOR STREAM (Press Ctrl+C in terminal to exit)\n");
    printf(" Timestamp (ms) | Temp (C) | Accel X, Y, Z (g)        | Gyro X, Y, Z (deg/s)\n");
    printf("------------------------------------------------------------\n");

    // Continuous streaming: one line every 50 samples, so the console is not flooded
    uint32_t sample_count = 0u;
    while (true) {
        const Tlp64 tlp = co_await target::pico2::g_io.async_await_stream(Channel::Telemetry);
        const auto sample = Icm42688p::parse_sample(tlp);
        sample_count++;
        if (sample_count % 50u == 0u) {
            const uint32_t ms = static_cast<uint32_t>(sample.timestamp_ns / 1000000ULL);
            printf("[%8lu ms] | %+5.1f C  | %+6.3f, %+6.3f, %+6.3f g | %+7.2f, %+7.2f, %+7.2f dps\n",
                   static_cast<unsigned long>(ms),
                   static_cast<double>(sample.temperature_c),
                   static_cast<double>(sample.accel_g[0]), static_cast<double>(sample.accel_g[1]),
                   static_cast<double>(sample.accel_g[2]),
                   static_cast<double>(sample.gyro_deg_s[0] - bias_x),
                   static_cast<double>(sample.gyro_deg_s[1] - bias_y),
                   static_cast<double>(sample.gyro_deg_s[2] - bias_z));
        }
    }
}

} // namespace

int main() {
    // 1. Console
    stdio_init_all();

    // Wait for the serial connection (continue after 3 s)
    for (int i = 0; i < 30; ++i) {
        ::sleep_ms(100);
    }

    printf("\n============================================================\n");
    printf(" INAV-ABSTRACTX: RP2350 PICO 2 W / ICM-42688-P BENCH TEST\n");
    printf("============================================================\n");

    // 2. Board wiring from the run-time configuration (defaults: SPI1 on GP10/11/12, CS GP13,
    //    INT1 on GP14, 24 MHz). The bench runs the chip at 1 kHz.
    static SensorConfig sc = ConfigRegistry::get().sensor;
    sc.imu_odr_hz = 1000u;
    sc.imu_accel_range_g = 16u;
    sc.imu_gyro_range_dps = 2000u;
    sc.imu_enable_drdy = true;

    // 3. AbstractX: SPI1 with DMA, the DRDY interrupt and the IMU's auto channel
    if (!target::pico2::start_abstractx(sc)) {
        halt("[ERROR] Failed to start AbstractX's IoProcessor (SPI pins must be GP10/11/12/13)!");
    }
    printf("[PASS] SPI1 at %lu Hz (SCK=GP%u, MOSI=GP%u, MISO=GP%u, CS=GP%u), DRDY on GP%u\n",
           static_cast<unsigned long>(sc.imu_spi.baud_hz), sc.imu_spi.sck_pin, sc.imu_spi.mosi_pin,
           sc.imu_spi.miso_pin, sc.imu_spi.cs_pin, sc.imu_spi.drdy_pin);

    // 4. One task, spawned once; the host loop steps the runtime
    if (!abstractx::spawn(bench_task(sc), "imu-bench")) {
        halt("[ERROR] Failed to spawn the bench task!");
    }
    target::pico2::run_host();
}
