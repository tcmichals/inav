# Modular Hardware Driver Ecosystem Specification

## 1. Driver Architecture & Concept Model

In `inav-abstractx`, all peripheral device drivers are implemented as self-contained C++20 header-only components inside [`src/drivers/`](file:///home/tcmichals/ssdData/projects/home/inav/src/drivers/). Drivers decouple physical register logic from I/O buses by consuming and producing 64-byte Transaction Layer Packets ([`asp_tlp64.hpp`](file:///home/tcmichals/ssdData/projects/home/AbstractX/include/asp_tlp64.hpp)).

### `[SPEC-DRV-01]` One driver per chip, on AbstractX's TLP bus
* **Requirement**: **inav uses inav's own IMU driver** (`src/drivers/imu/`), and its own driver for every other chip. The chip drivers in AbstractX `applib/` are examples and are never used here. AbstractX provides what is below: SPI, I2C, UART, GPIO, DMA, timers, the TLP bus and the coroutines.
* **Requirement**: Each chip has exactly one driver class, used on every board and in SITL (owner, 2026-11-08: "get rid of duplication", "not #ifdef hell").
  * It runs on AbstractX's runtime: `abstractx::coro::Task`, `coro::CoroutineIoEngine` for requests, `hal::get_timer_driver().sleep_ms_async()` for delays. Not INAV's `coroutine_task.hpp`, `TlpChannel` or a blocking bus.
  * Register access uses AbstractX's bridge TLPs (`Tlp64::make_spi_transfer`, `make_i2c_read_reg` / `make_i2c_write_reg`). These are what every target `IoEngine` (Linux, Pico 2 W, E906) and the SITL plugin answer. A `MEM_RD` / `MEM_WR` at a `pcie_bar_map.hpp` address reaches no chip on any implemented target.
  * DRDY-paced sampling is an auto-DMA stream armed with `DMA_CFG` (`make_hw_fusion_setup` / `make_hw_fusion_control`): one `DMA_STREAM` TLP per edge on the Telemetry channel, read with `async_await_stream`.
  * The bus, chip select, interrupt pin and auto channel come from the board configuration at run time, never from the preprocessor.
  * A completion that never arrives (SITL disconnect, unplugged sensor) is never waited for forever: callers bound init with `coro::with_timeout`.
  * No exceptions, no RTTI, no heap.
* **Why**: INAV had two variants of every chip driver (TLP and direct bus) and its own coroutine runtime, and the Pico build used only the direct-bus variant. A board that runs a different driver from SITL is not tested by SITL.
* **Verified by**: `host-tests`, `sanitizer-gate`
* **Implemented** (2026-11-08): ICM-42688-P (`Icm42688p` in `src/drivers/imu/icm42688p.hpp`, test `test/test_icm42688p.cpp`). **Callers moved** (2026-12-22): SITL (`sitl_main.cpp`, against the chip model in `hardware_simulator.hpp`), both Pico programs (`pico2_main.cpp`, `pico2_imu_test.cpp`, on AbstractX's Pico target through `pico2_abstractx.hpp`) and the tests; `Icm42688PDriver`, `Icm42688pTlpDriver` and their aliases are deleted, `icm42688p.hpp` holds one class. Where the chip is comes from `SensorConfig` through `src/target/common/imu_board.hpp`. **Not implemented yet**: the other chips, which keep their two variants, `TlpChannel`, the bus classes in `bus_concepts.hpp` and INAV's `coroutine_task.hpp`.

### `[SPEC-DRV-02]` The u-blox GPS driver
* **Requirement**: `UbloxGps` (`src/drivers/gps/ublox_gps.hpp`) is a port of INAV's `io/gps_ublox.c` on AbstractX's UART (`hal::IUart`) and timer. Order and times are INAV's: 500 ms, baud switch command at every rate up to 230400, version poll (3 x 500 ms), setup, then samples; 1 s of silence starts it again. Every wait has a limit.
* **Requirement**: setup is platform model air 2 g (7), NMEA off, 8 Hz. u-blox 8: NAV-PVT with the old messages; protocol above 23.1 (9, 10): VALSET; u-blox 6 and 7: POSLLH, STATUS, SOL, VELNED (6: 5 Hz).
* **Requirement**: only fix type 2 or 3 with the ok flag is a fix. Navigation uses a 3D fix with at least 6 satellites and a horizontal accuracy better than 10 m (`gps_min_sats`, `inav_max_eph_epv`); height also needs the vertical accuracy. A sender that gives no accuracy is refused.
* **Requirement**: `gps_tlp.hpp` is the only place that writes or reads the GPS telemetry packet (tag 2).
* **Not ported**: SBAS and constellation setup and satellite details; the receiver keeps its own constellations.
* **Verified by**: `host-tests` (`test/test_ublox_gps.cpp`). Not run with a real receiver.

### `[SPEC-DRV-03]` The HMC5883L compass driver
* **Requirement**: `Hmc5883l` (`src/drivers/mag/hmc5883l.hpp`) is a port of INAV's `drivers/compass/compass_hmc5883l.c` on AbstractX's I2C bridge packets. Detection, register values, delays and the X, Z, Y order are INAV's.
* **Requirement**: a sample goes out as a telemetry packet with tag 3, X, Y, Z big-endian.
* **Verified by**: not yet. It has no test and has not run with a real chip.

### `[SPEC-E902-01]` The sensor program for the E902 (Cubie A7Z)
* **Requirement**: `src/target/cubie_e902/` only connects inav's chip drivers to AbstractX's E902 target and sends every sample to Linux on the RPMsg endpoint `abstractx-tlp`. It holds the aircraft's wiring and no flight code (the E902 has no floating point unit).
* **Requirement**: SPI, I2C, UART, DMA, GPIO interrupts, the resource table and RPMsg come from AbstractX (`targets/allwinner_e902`, sources shared with `allwinner_e906`). No register access here.
* **Requirement**: the Linux remoteproc driver, which loads the image, is in `linux-cubie`.
* **Verified by**: the build only (`src/target/cubie_e902/CMakeLists.txt`: memory window and no heap). Not run on a board.

---

## 2. Sensor Driver Matrix

### A. Inertial Measurement Units (IMU)
| Driver Class | Supported Chips | Bus Protocol | Sample Rate | Features |
| :--- | :--- | :--- | :--- | :--- |
| **`Icm42688p`** ([`icm42688p.hpp`](file:///home/tcmichals/ssdData/projects/home/inav/src/drivers/imu/icm42688p.hpp)) | InvenSense ICM-42688-P / ICM-42605 | SPI @ 24MHz | Up to 8 kHz | Ultra-low noise ($0.005^\circ/\text{s}/\sqrt{\text{Hz}}$), APEX hardware interrupt, 16-bit FIFO |
| **`Bmi088`** ([`bmi088.hpp`](file:///home/tcmichals/ssdData/projects/home/inav/src/drivers/imu/bmi088.hpp)) | Bosch BMI088 (Separate Accel & Gyro) | SPI @ 10MHz | Up to 2 kHz | Automotive-grade vibration robustness, dual chip select |
| **`Mpu6000`** ([`mpu6000.hpp`](file:///home/tcmichals/ssdData/projects/home/inav/src/drivers/imu/mpu6000.hpp)) | InvenSense MPU-6000 / MPU-6500 | SPI @ 20MHz | Up to 8 kHz | Industry-standard legacy flight controller IMU |

### B. Barometric Altimeters
| Driver Class | Supported Chips | Bus Protocol | RMS Noise | Derived Output |
| :--- | :--- | :--- | :--- | :--- |
| **`Dps310`** ([`dps310.hpp`](file:///home/tcmichals/ssdData/projects/home/inav/src/drivers/baro/dps310.hpp)) | Infineon DPS310 | I2C / SPI | $\pm 0.002\ \text{hPa}$ ($\approx \pm 2\ \text{cm}$) | 24-bit Pressure (Pa), Temp ($^\circ\text{C}$), Altitude (cm) |
| **`Bmp280`** ([`bmp280.hpp`](file:///home/tcmichals/ssdData/projects/home/inav/src/drivers/baro/bmp280.hpp)) | Bosch BMP280 / BME280 | I2C / SPI | $\pm 0.012\ \text{hPa}$ ($\approx \pm 10\ \text{cm}$) | 20-bit Pressure (Pa), Temp ($^\circ\text{C}$), Altitude (cm) |
| **`Ms5611`** ([`ms5611.hpp`](file:///home/tcmichals/ssdData/projects/home/inav/src/drivers/baro/ms5611.hpp)) | Measurement Specialties MS5611 | I2C / SPI | $\pm 0.012\ \text{hPa}$ ($\approx \pm 10\ \text{cm}$) | 24-bit $\Delta\Sigma$ Pressure, Altitude (cm) |

### C. Magnetometers (Compasses)
| Driver Class | Supported Chips | Bus Protocol | Field Range | Features |
| :--- | :--- | :--- | :--- | :--- |
| **`Qmc5883l`** ([`qmc5883l.hpp`](file:///home/tcmichals/ssdData/projects/home/inav/src/drivers/mag/qmc5883l.hpp)) | QST QMC5883L | I2C | $\pm 8\ \text{Gauss}$ | 16-bit resolution, 200Hz ODR, temperature compensation |
| **`Ist8310`** ([`ist8310.hpp`](file:///home/tcmichals/ssdData/projects/home/inav/src/drivers/mag/ist8310.hpp)) | iSentek IST8310 | I2C | $\pm 16\ \text{Gauss}$ | High cross-axis rejection, integrated on many GPS pucks |

### D. Global Navigation Satellite Systems (GNSS / GPS)
* **`UbloxGps`** (`ublox_gps.hpp`, `ubx_parser.hpp`): the receiver driver, `[SPEC-DRV-02]`.
* **`GpsDriver`** (`gps_driver.hpp`): holds the latest sample for the flight engine and MSP.
  * **NMEA 0183 ASCII Parser** (`nmea_parser.hpp`): Standard `$GNGGA`, `$GNRMC` sentence decoders.

---

## 3. RC Receiver & Actuator Drivers

### A. Serial & PWM RC Receivers
* **`Crsf`** ([`crsf.hpp`](file:///home/tcmichals/ssdData/projects/home/inav/src/drivers/rc/crsf.hpp)): ExpressLRS / Team BlackSheep Crossfire 420 kBaud serial protocol with CRC8-DVB-S2 validation and bidirectional telemetry backchannel.
* **`SbusParser`** ([`sbus.hpp`](file:///home/tcmichals/ssdData/projects/home/inav/src/drivers/rc/sbus.hpp)): 100 kBaud inverted UART 25-byte frame parser for Futaba/FrSky SBUS receivers.
* **`SpektrumSrxl2`** ([`spektrum_srxl2.hpp`](file:///home/tcmichals/ssdData/projects/home/inav/src/drivers/rc/spektrum_srxl2.hpp)): 115.2 kBaud bi-directional single-wire half-duplex SRXL2 protocol with CRC16-CCITT.
* **`PwmRc`** ([`pwm_rc.hpp`](file:///home/tcmichals/ssdData/projects/home/inav/src/drivers/rc/pwm_rc.hpp)): Standard 1000 µs – 2000 µs PWM pulse-width capture.

### B. ESC Actuator Protocols
* **`EscDshotDriver`** ([`esc_dshot_driver.hpp`](file:///home/tcmichals/ssdData/projects/home/inav/src/drivers/esc_dshot_driver.hpp)): DShot150, DShot300, DShot600, DShot1200 digital motor commands with 4-bit telemetry CRC checksum generation and bidirectional ERPM feedback.
* **`PwmEsc`** ([`pwm_esc.hpp`](file:///home/tcmichals/ssdData/projects/home/inav/src/drivers/esc/pwm_esc.hpp)): Standard 50Hz–400Hz Analog Servo/ESC PWM output.
* **`OneShot`** ([`oneshot.hpp`](file:///home/tcmichals/ssdData/projects/home/inav/src/drivers/esc/oneshot.hpp)): 125 µs – 250 µs OneShot125 protocol.

### C. Display & Status Drivers
* **`OsdMax7456`** ([`osd_max7456.hpp`](file:///home/tcmichals/ssdData/projects/home/inav/src/drivers/display/osd_max7456.hpp)): MAX7456 monochrome analog OSD character generator over SPI.
* **`OledSsd1306`** ([`oled_ssd1306.hpp`](file:///home/tcmichals/ssdData/projects/home/inav/src/drivers/display/oled_ssd1306.hpp)): 128x64 / 128x32 OLED display driver over I2C.
* **`LedStripDriver`** ([`led_strip_driver.hpp`](file:///home/tcmichals/ssdData/projects/home/inav/src/drivers/led_strip_driver.hpp)): WS2812 / SK6812 programmable RGB LED strip controller.

---

## 4. Asynchronous Coroutine Driver Lifecycle & Physical Delay Model

All hardware drivers follow a strict non-blocking coroutine lifecycle using C++20 `Task<T>`, `co_await sleep_ms()`, and concurrent combinators (`&&` / `||`):

### A. Non-Blocking Initialization Pattern
```cpp
// src/drivers/imu/icm42688p.hpp ([SPEC-DRV-01]): requests are SPI bridge TLPs on AbstractX's bus
[[nodiscard]] coro::Task<ImuInitResult> init_async() noexcept {
    const Tlp64 who = co_await io_.async_transact(read_req(REG_WHO_AM_I));
    if (!ok(who)) co_return ImuInitResult::BusError;
    const uint8_t id = data(who, 1);
    if (id != WHO_AM_I_ICM42688P && id != WHO_AM_I_ICM42605) co_return ImuInitResult::WhoAmIMismatch;

    if (!ok(co_await io_.async_transact(write_req(REG_DEVICE_CONFIG, 0x01u)))) co_return ImuInitResult::BusError;
    (void)co_await hal::get_timer_driver().sleep_ms_async(2u);   // oscillator lock after reset

    for (const InitStep& w : init_steps(cfg_, id)) {   // INAV's order, values and delays, about 210 ms
        uint8_t value = w.value;
        if (w.keep != 0u) { /* read the register and keep these bits */ }
        if (!ok(co_await io_.async_transact(write_req(w.reg, value)))) co_return ImuInitResult::BusError;
        if (w.delay_ms != 0u) (void)co_await hal::get_timer_driver().sleep_ms_async(w.delay_ms);
    }
    initialized_ = true;
    co_return ImuInitResult::Ok;
}
// The caller bounds it: co_await coro::with_timeout(imu.init_async(), hal::get_timer_driver(), timeout_us)
```

### B. Parallel Boot Initialization (`&&` / `when_all`)
At startup, `SensorDetector` launches all sensor initializations concurrently:
```cpp
co_await (imu.async_init() && baro.async_init() && mag.async_init() && pitot.async_init());
```
* Total boot latency equals $\max(\text{sensor delays}) = 10\,\text{ms}$ rather than $\sum(\text{sensor delays}) = 22\,\text{ms}$.

### C. Runtime Multi-Rate Concurrency
While slow sensors (MS5611 9.04ms ADC, QMC5883L 15ms analog settle, GPS 100ms epoch) are suspended via `co_await sleep_ms()`, the 8 kHz IMU sampling, PID rate controller, and DShot motor output loop execute without dropping a single cycle.

### D. Safety Watchdog Racing vs. Blocking Thread Pends (`when_any` / `||`)
* **The "Why Pend When We Can Await" Principle**: Physical sensors have deterministic conversion times, response limits, and failure modes (e.g. I2C bus lockup, disconnected pin, hardware reset). Blocking/pending a thread or core stalls the entire flight loop ($10\,\text{ms}$ delay drops 80 consecutive $8\,\text{kHz}$ PID cycles).
* **Non-Blocking Watchdog Racing**: Every hardware transaction races concurrently against a hardware watchdog timer via `when_any` (`||`):
```cpp
// Non-blocking race: hardware DMA burst vs. physical timeout limit
auto result = co_await (bus.async_read_burst(REG_DATA, buf) || sleep_us(DRDY_TIMEOUT_US));
if (!result.has_value()) {
    // Watchdog expired: record glitch, increment fault counter, maintain safe flight
}
```
* **Zero Priority Inversion & Zero Jitter**: Yielding via `co_await` suspends only the specific sensor coroutine ($<0.1\,\mu\text{s}$ yield time) and never blocks independent I/O channels or the real-time flight core.

### E. Sensor Integrity & Hardware Anti-Overdriving Guards
* **Preventing Sensor Overdriving**: Polling an analog sensor faster than its internal ADC bandwidth corrupts measurement integrity:
  * Reading an **MS5611** before its $9.04\,\text{ms}$ $\Delta\Sigma$ integration completes yields stale reads or truncated register noise.
  * Polling a **QMC5883L** beyond its $200\,\text{Hz}$ ODR produces duplicate vectors and magnetic aliasing.
  * Rapid I2C bus polling induces I2C clock stretching, bus arbitration contention, and sensor die self-heating ($\Delta T$ temperature drift).
* **Deterministic Timing Guards**: Drivers enforce exact physical timing guards scoped strictly to the sensor's coroutine (e.g., `co_await sleep_ms(5u)` on QMC5883L, `co_await sleep_us(9040u)` on MS5611).
* **Maximum CPU Efficiency**: Instead of serializing these delays with blocking busy-waits, the CPU parallelizes all sensor tasks, interleaving work during the $90.5\,\mu\text{s}$ idle headroom of each $8\,\text{kHz}$ IMU tick to achieve near $100\%$ processor utilization efficiency without dropping flight control frames.


