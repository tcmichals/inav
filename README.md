# `inav-abstractx` Flight Control Engine

[![C++20 Standard](https://img.shields.io/badge/C%2B%2B-20-blue.svg)](https://en.cppreference.com/w/cpp/20)
[![License: GPL v3](https://img.shields.io/badge/License-GPLv3-blue.svg)](LICENSE.md)

---

## 1. Overview

> **Direction since 2026-12-26**: INAV's own C code flies the aircraft, and AbstractX replaces its scheduler and carries the data ([PLAN.md](PLAN.md)). The C++ flight code described below is frozen and kept for comparison. Do not fly it.

`inav-abstractx` is a high-performance C++20 flight controller that unifies **INAV 3D autonomous navigation** with **Betaflight high-speed acro stick dynamics**. Powered by the **AbstractX C++20 API**, it completely eliminates legacy busy-waiting loops, blocking sleeps, and sequential register polling in favor of non-blocking stackless coroutines and 64-byte PCIe Transaction Layer Packets (`Tlp64`).

**Status (2026-12-23)**: runs on the bench on the Cubie A7Z with a real IMU, compass and GPS. No motor output there yet, no RC from
the FPGA yet, and it has not flown.

Target platforms:
- **Radxa Cubie A7Z**: Linux flight loop + RISC-V E902 that reads the sensors, linked by shared memory or RPMsg.
- **Allwinner Cubie A5E**: Linux `PREEMPT_RT` octa-core mission computer + RISC-V E906 co-processor via RPMsg.
- **Raspberry Pi Pico 2 / Pico 2 W**: RP2350 dual Cortex-M33 real-time flight core with triple PIO hardware offloading (DShot, CRSF, Auto-SPI IMU burst).
- **QMTECH Zynq-7020 (XC7Z020)**: Dual ARM Cortex-A9 + Xilinx Artix-7 FPGA fabric with single-cycle 64-byte parallel PCIe/AXI DMA streaming.
- **ESP32-P4-WIFI6 (Kit A / Slim)**: Dual-core 400 MHz RISC-V companion with 2-lane MIPI-CSI 120 fps optical flow camera and Wi-Fi 6 telemetry.
- **Linux Desktop SITL**: 6-DOF multicopter software-in-the-loop simulation with INAV Configurator TCP server (port 5760).

### Where the flight code comes from: INAV and Betaflight

This is not a build of upstream INAV. The flight code is a mix of **INAV** and **Betaflight**, ported to C++20, and runs on **AbstractX**:

| Part | From |
| :--- | :--- |
| Attitude (AHRS), position estimator, navigation, RTH, landing, wind estimator | INAV |
| Failsafe, EZ-Tune, autotune, Smith predictor, RPM filter, dynamic notch, dynamic LPF | INAV |
| Rate PID: P, I, D and feedforward scaling, feedforward, anti-gravity, D-min, thrust linearization | Betaflight |
| Rate PID: D-term filters, I-term rotation, angle and horizon mode | INAV, with Betaflight's `rotateVector()` and earth-reference yaw |
| Mixer, airmode, PT1 / PT2 / PT3 and biquad filters | Both |
| Chip drivers with an INAV source: u-blox GPS, HMC5883L | INAV |
| ESC passthrough | Betaflight |
| MSP protocol | INAV |
| SPI, I2C, UART, GPIO, DMA, timers, RPMsg, coroutines, TLP bus | AbstractX, not in this repository |

Reference versions: INAV `940b9281` (`external/inav`), Betaflight `d593400a0` (`external/betaflight`). Each source file names its upstream files in its header; section 4 lists them.

**Rule**: a ported part behaves like its source, defaults included. A difference is a fault unless the owner decided it and it is listed in [`docs/ENGINEERING_LOG.md`](docs/ENGINEERING_LOG.md). The differences known today are in the entry of 2026-12-23.

### Workspace Integration (`flight`)
`inav` is integrated, tested, and pinned inside the [`tcmichals/flight`](https://github.com/tcmichals/flight) repository workspace. The parent `flight` manifest ([`default.xml`](../flight/default.xml)) coordinates tested git revisions across `inav`, `AbstractX`, `abstractx-fpga`, and `pio2`. When working within the `flight` workspace, `CMakePresets.json` passes `ABSTRACTX_PATH` automatically.

> [!IMPORTANT]
> **Upstream Synchronization & Merge Invariant**:
> Upstream INAV's original documentation, setup instructions, and feature guide are preserved in [`docs/inav.md`](docs/inav.md). When synchronizing or merging submodules (`external/inav` or `external/betaflight`), this root `README.md` is strictly authoritative for the C++20 flight engine architecture and must never be overwritten by upstream legacy README files.

---

## 2. Architecture & AbstractX API Mandate

### Zero Busy-Waiting Loops (`while/for` Register Elimination)
All legacy synchronous loops (`while (!ready) poll()`, `delay_ms()`) are strictly eliminated. All sensor drivers and flight engines operate exclusively via non-blocking C++20 coroutines:
- **`co_await tlp_channel.async_transaction(req)`**: Dispatches PCIe TLPs over lock-free point-to-point SPSC rings (e.g. E906 $\leftrightarrow$ Linux) or atomic MPSC queues (multi-coroutine) and suspends the coroutine ($<0.05\,\mu\text{s}$ swap) until hardware completion.
- **`when_any(hardware_task, timeout_task)` (`||`)**: Watchdog racing prevents bus lockups and achieves minimum latency upon DMA return.
- **`when_all(sensor1_init, sensor2_init)` (`&&`)**: Multi-sensor boot initialization executes in parallel, scaling total boot latency to $\max(\text{delays})$ instead of $\sum(\text{delays})$.
- **Autonomous Auto-DMA Hardware Offload**: Offloads 8 kHz IMU SPI transactions from the CPU to dedicated FPGA/PIO/co-processor state machines upon physical DRDY GPIO edge interrupts, streaming 64-byte `ASP_TLP_TYPE_DMA_STREAM` frames directly into lock-free SPSC rings ($\approx 80\,\text{ns}$ L1 cache-line copy).

```
+───────────────────────────────────────────────────────────────────────────────────────────+
│ TOP LEVEL: Sensor Drivers & Flight Core (C++20 Coroutines)                                │
│                                                                                           │
│  - Drivers: ICM-42688-P, BMP280, QMC5883L, MS4525DO, GPS (UBLOX), CRSF / ELRS             │
│  - Generates Transaction Layer Packets (TLP) via TlpChannel                               │
│  - Suspends execution via co_await on hardware I/O and conversion delays                  │
│  - Decoupled from physical register maps and MCU HAL implementations                     │
+─────────────────────────────────────────────┬─────────────────────────────────────────────+
                                              │
     [Dedicated Outbound SPSC Ring]           │   [Inbound SPSC / MPSC Channel Multiplexer]
                                              │
+─────────────────────────────────────────────▼─────────────────────────────────────────────+
│ BOTTOM HALF: Hardware I/O Scheduler & Transport Layer                                     │
│                                                                                           │
│  - Consumes TLP requests from the outbound ring buffer                                    │
│  - Routes requests by BAR address to target hardware backend:                             │
│      ├── Cubie A5E Linux SBC (Allwinner A523 Octa-Core Cortex-A55 PREEMPT_RT)             │
│      ├── QMTECH Zynq-7020 FPGA (XC7Z020 64-byte BRAM AXI-Lite /dev/uio0 bridge)          │
│      ├── Sipeed Tang Nano 20K / Primer 20K (GW2A-18 Dual-SPI 64-byte TLP offloader)       │
│      ├── RP2350 PIO State Machines & DMA (PioImuReader, DShot PIO, CRSF PIO)               │
│      ├── ESP32-P4 Dual-Core RISC-V DMA, MIPI-CSI ISP & Wi-Fi 6 Companion Transport       │
│      ├── Microcontroller SPI / I2C / UART HAL                                             │
│      └── SITL Simulator / Test Injection Harness                                         │
│  - Pushes timestamped responses to inbound ring buffer to resume coroutines               │
+───────────────────────────────────────────────────────────────────────────────────────────+
```

---

## 3. Technical Rationale: Execution Models & TLP Sizing

### 3.1 Execution Models for Asynchronous Sensor Delays

Flight controllers must coordinate physical sensor settling and conversion delays without blocking real-time control loops:
- **MS5611 Barometer**: 9.04 ms delta-sigma ADC integration time.
- **ICM-42688-P IMU**: 2 ms internal RC oscillator lock and gyro power-up settling.
- **BMP280 Barometer**: 4.5 ms IIR filter conversion latency.
- **BMI088 IMU**: 50 ms accelerometer power-up delay.
- **SPI DMA / I2C Bus Transfers**: 50–500 µs asynchronous transfer durations.

#### Architectural Paradigms

1. **Preemptive Multithreading (RTOS Architecture)**:
   - Used in RTOS-based flight controllers (such as NuttX or ChibiOS).
   - Provides POSIX compliance, modular driver threading, and process isolation across dedicated tasks.
   - Requires per-thread stack memory allocation and thread synchronization primitives (mutexes, semaphores).

2. **Cooperative Periodic Schedulers (C Single-Stack Architecture)**:
   - Used in traditional embedded flight controllers (such as upstream INAV and Betaflight).
   - Highly lightweight single-stack design executing periodic callback tasks via timer checks (`micros()`) and explicit state enums.

3. **Stackless C++20 Coroutines (`inav-abstractx` Architecture)**:
   - Combines linear, sequential code structure (`co_await sleep_ms(10)` / `co_await tlp_channel.send_recv()`) with non-blocking cooperative scheduling.
   - The compiler generates suspension state records into pre-allocated static memory pools (`CoroutineStaticPool`), ensuring **zero dynamic heap allocation** (`malloc`, `free`, `new`, `delete`) in the real-time flight path.
   - Provides sub-microsecond suspension overhead ($<0.05\text{ µs}$) on a single execution stack.
   - Employs parallel combinators:
     - `when_any(io_task, timeout_task)` (`||`): Races hardware transactions against hardware watchdog timers for immediate return upon DMA completion.
     - `when_all(init_imu, init_baro, init_mag)` (`&&`): Executes multi-sensor initialization concurrently during boot.

#### Architectural Trade-Off Matrix

| Design Dimension | Preemptive RTOS (Threads) | Cooperative Task Scheduler (C) | Stackless Coroutines (C++20) |
| :--- | :--- | :--- | :--- |
| **Execution Paradigm** | Preemptive OS threads | Cooperative tick-based task array | Cooperative stackless coroutines |
| **Stack Memory Model** | Dedicated stack per thread ($2\text{–}8\text{ KB}$ each) | Single execution stack ($\approx 4\text{–}8\text{ KB}$) | Single execution stack + static coroutine pool |
| **Inter-Task Coordination** | Mutexes, semaphores, queues | Shared structs with rate guards | Dedicated point-to-point SPSC rings & MPSC event queues / Channel Multiplexers |
| **Context Switch Mechanism** | OS kernel register save/restore | Function call dispatch | Coroutine frame pointer swap |
| **Driver Control Flow** | Blocking OS calls or thread loops | Multi-step state machine enums | Sequential expressions with `co_await` |
| **Dynamic Memory Model** | Runtime thread/queue allocations | Static global memory | Static memory pools (0 runtime heap bytes) |

---

### 3.2 Parallel Boot Initialization (`when_all`)

By initiating sensor startup sequences concurrently, total cold-boot hardware initialization time scales to the longest individual sensor settling delay:

$$\text{Sequential Startup:} \quad T_{\text{boot}} = \sum_{i=1}^N T_{\text{init}, i} \approx 1.4\text{–}1.5\text{ s}$$

$$\text{Concurrent Startup (`when_all`):} \quad T_{\text{boot}} = \max_{i=1}^N(T_{\text{init}, i}) \approx 1.0\text{–}1.1\text{ s}$$

---

### 3.3 TLP Bus

INAV uses AbstractX's 64-byte TLP format and register map and keeps no copy of either: `AbstractX/docs/tier2_contracts/TLP_BUS_SPECIFICATION.md`, `AbstractX/include/asp_tlp64.hpp`, `AbstractX/include/pcie_bar_map.hpp`. FPGA blocks and their profiles are documented in `abstractx-fpga`.

---

### 3.4 Generic Autonomous Auto-DMA Pipeline (Any IMU with ISR / GPIO Trigger)

High-rate flight dynamics (8 kHz loop frequency) require sub-microsecond IMU data delivery to minimize phase lag in the Rate PID controller. In traditional flight stacks, the CPU polls registers or triggers sequential SPI transactions upon interrupt arrival, consuming up to $14\,\mu\text{s}$ of CPU execution time while stalling on SPI bus serialization.

`inav-abstractx` incorporates a **hardware-offloaded Auto-DMA pipeline** compatible with any IMU providing a physical Data-Ready (DRDY) or GPIO interrupt signal. The hardware state machine autonomously clocks the sensor burst read upon detecting the physical pin edge, encapsulates the raw bytes into a 64-byte `ASP_TLP_TYPE_DMA_STREAM` (`0x10`) packet, and streams it directly into lock-free SPSC rings (`SpscTlpRing`) with zero CPU involvement.

```
+───────────────────────────────────────────────────────────────────────────────────────────+
│ PHYSICAL IMU SENSOR (ICM-42688-P / MPU-6000 / BMI088)                                     │
│  - Internal ODR: 8 kHz gyro + accel hardware sampling                                     │
│  - Asserts physical DRDY interrupt pin when raw registers are ready                       │
+─────────────────────────────────────────────┬─────────────────────────────────────────────+
                                              │ Physical DRDY Edge (Rising / Falling)
                                              ▼
+───────────────────────────────────────────────────────────────────────────────────────────+
│ AUTONOMOUS HARDWARE ENGINE (Zero-CPU Ingestion)                                           │
│  ├── QMTECH Zynq-7020 PL: asp_imu_auto_dma.sv (Single-cycle AXI SPI burst -> PL BRAM)    │
│  ├── RP2350 Pico 2: PIO2 State Machine + DMA Channel (Direct SPI FIFO -> SPSC Ring)       │
│  └── Cubie A5E: E906 RISC-V PLIC IRQ -> Circular DMA -> VirtIO RPMsg (addr 1024)          │
+─────────────────────────────────────────────┬─────────────────────────────────────────────+
                                              │ Autonomous 64-Byte TLP Stream (Type 0x10, Tag 1)
                                              ▼
+───────────────────────────────────────────────────────────────────────────────────────────+
│ FLIGHT ENGINE: SpscTlpRing Ingestion (<80 ns L1 Cache Line Copy)                          │
│  - FlightEngineTemplate::run_loop() demultiplexes incoming TLP by tag / channel          │
│  - Driver Top-Half parse_tlp() converts raw burst to calibrated ImuSample                 │
│  - Dynamic Gyro Notch FFT + Betaflight Rate PID loop executed at 8 kHz                    │
+───────────────────────────────────────────────────────────────────────────────────────────+
```

#### Compile-Time `AutoDmaCapableImu` C++20 Concept
In [`src/target/common/auto_dma_manager.hpp`](src/target/common/auto_dma_manager.hpp), any sensor driver conforms to generic Auto-DMA through static concept validation:
```cpp
template <typename T>
concept AutoDmaCapableImu = requires(std::span<const uint8_t> raw, uint64_t ts, const Tlp64& tlp) {
    { T::auto_dma_profile() } -> std::same_as<ImuAutoDmaProfile>;
    { T::parse_raw_burst(raw, ts) } -> std::same_as<ImuSample>;
    { T::parse_tlp(tlp) } -> std::same_as<ImuSample>;
};
```

#### Supported Sensor Profiles & Hardware Offloading
- **TDK ICM-42688-P** ([`src/drivers/imu/icm42688p.hpp`](src/drivers/imu/icm42688p.hpp)): Burst starting at register `0x1D` (`REG_TEMP_DATA1`), length 14 bytes (`Temp[0..1]`, `Accel[2..7]`, `Gyro[8..13]`), positive rising edge, 24 MHz SPI.
- **InvenSense MPU-6000** ([`src/drivers/imu/mpu6000.hpp`](src/drivers/imu/mpu6000.hpp)): Burst starting at register `0x3B` (`REG_ACCEL_XOUT_H`), length 14 bytes (`Accel[0..5]`, `Temp[6..7]`, `Gyro[8..13]`), positive rising edge, 20 MHz SPI.
- **Bosch BMI088** ([`src/drivers/imu/bmi088.hpp`](src/drivers/imu/bmi088.hpp)): Gyro burst starting at register `0x02` (`REG_RATE_X_LSB`), length 6 bytes (Little-Endian `Gyro X, Y, Z`), positive rising edge, 10 MHz SPI.

#### Packets
Setup, control and stream packets (`ASP_TLP_TYPE_DMA_CFG`, `ASP_TLP_TYPE_DMA_STREAM`) are AbstractX's, defined in `AbstractX/docs/tier2_contracts/TLP_BUS_SPECIFICATION.md`. INAV's own convention is the stream tag: 1 IMU, 2 GPS, 3 Mag, 4 Baro, 5 Pitot.

---

## 4. Subsystem Implementation & Upstream Parity

Algorithms are ported from upstream C sources in [`external/inav/src/main/`](external/inav/src/main/) and [`external/betaflight/src/main/`](external/betaflight/src/main/):

| Subsystem | Upstream Reference | C++20 Implementation | Description |
| :--- | :--- | :--- | :--- |
| **Auto-DMA IMU Pipeline** | `inav/src/main/drivers/bus_spi.c`<br>`accgyro_spi_*.c` | [`src/target/common/auto_dma_manager.hpp`](src/target/common/auto_dma_manager.hpp)<br>[`src/drivers/imu/imu_base.hpp`](src/drivers/imu/imu_base.hpp) | Concept-based autonomous hardware DRDY/ISR offloading for any IMU (ICM-42688-P, MPU-6000, BMI088) with 64-byte `ASP_TLP_TYPE_DMA_STREAM` ingestion. |
| **Mahony AHRS** | `inav/src/main/flight/imu.c` | [`src/flight/attitude.hpp`](src/flight/attitude.hpp) | 11-stage Mahony orientation filter with centrifugal acceleration compensation ($\vec{a}_{\text{cent}} = \vec{v} \times \vec{\omega}$), gravity vector weighting, and magnetometer/GPS fusion. |
| **Dynamic Gyro Notch** | `inav/src/main/flight/gyroanalyse.c` | [`src/flight/gyro_analyse.hpp`](src/flight/gyro_analyse.hpp) | 4-stage FFT analysis pipeline using Hanning windowing and parabolic peak interpolation for center frequency tracking. |
| **Dynamic Gyro LPF** | `inav/src/main/flight/dynamic_lpf.c` | [`src/flight/dynamic_lpf.hpp`](src/flight/dynamic_lpf.hpp) | 1st/2nd-order dynamic low-pass filter scaled to throttle and motor RPM. |
| **Rate PID & Acro** | `betaflight/src/main/flight/pid.c`<br>`inav/src/main/flight/pid.c` | [`src/flight/pid.hpp`](src/flight/pid.hpp) | Betaflight Rate PID loop with Feedforward 2.0, Anti-Gravity quadratic boost, D-Min scaling, and PT1/PT2/Biquad filtering. |
| **Inertial Position Estimator**| `inav/src/main/navigation/navigation_pos_estimator.c` | [`src/flight/pos_estimator.hpp`](src/flight/pos_estimator.hpp) | 2nd-order complementary position estimator fusing accelerometer, barometer, and GPS data with continuous accelerometer bias tracking. |
| **3D Navigation Suite** | `inav/src/main/navigation/navigation.c` | [`src/flight/navigation.hpp`](src/flight/navigation.hpp) | Waypoint loitering, S-curve kinematic velocity profiling ($v = \min(v_{\text{max}}, \sqrt{2ad})$), and 3-phase Return-to-Home (RTH). |
| **AutoTune & EZ-Tune** | `inav/src/main/flight/pid_autotune.c`<br>`ez_tune.c` | [`src/flight/autotune.hpp`](src/flight/autotune.hpp)<br>[`src/flight/ez_tune.hpp`](src/flight/ez_tune.hpp) | Åström-Hägglund relay limit-cycle tuning and 3-slider parameter synthesis. |
| **DShot RPM Filtering** | `inav/src/main/flight/rpm_filter.c` | [`src/flight/rpm_filter.hpp`](src/flight/rpm_filter.hpp) | Cascaded biquad notch filters tracked to motor telemetry RPM harmonics. |
| **Flight Mixer** | `inav/src/main/flight/mixer.c`<br>`betaflight/src/main/flight/mixer.c` | [`src/flight/mixer.hpp`](src/flight/mixer.hpp) | Multi-rotor and fixed-wing motor/servo output mixing, airmode logic, and torque limiting. |
| **Failsafe System** | `inav/src/main/flight/failsafe.c` | [`src/flight/failsafe.hpp`](src/flight/failsafe.hpp) | 2-stage failsafe engine handling signal loss detection, level descent, and emergency landing/RTH procedures. |
| **Blackbox CTF Logging** | `inav/src/main/blackbox/blackbox.c` | [`src/logging/blackbox_ctf.hpp`](src/logging/blackbox_ctf.hpp) | Common Trace Format binary event logging and high-rate flight data streaming. |
| **MSP Serial Protocol** | `inav/src/main/io/msp.c` | [`src/msp/msp_protocol.cpp`](src/msp/msp_protocol.cpp) | MSP v1 and MSP v2 serialization compatible with INAV Configurator (TCP port 5760). |

---

## 5. Supported Target Platforms

| Target Platform | Processor / Architecture | Peripherals & Interfaces | Role |
| :--- | :--- | :--- | :--- |
| **Allwinner Cubie A5E** | Octa-Core Cortex-A55 Linux `PREEMPT_RT` + RISC-V E906 (400 MHz) | RPMsg / VirtIO async channels, isolated CPU Core 3 (`SCHED_FIFO 99`), epoll peripheral manager. | High-level autonomous mission computer & coprocessor bridge |
| **Radxa Cubie A7Z** (Allwinner A733) | Cortex-A76/A55 Linux `PREEMPT_RT` + RISC-V E902 | E902: ICM-42688-P at 4 kHz, HMC5883L, u-blox GPS. Linux: flight loop on core 7, MSP on TCP 5760. | Flight controller, on the bench only |
| **RP2350 Pico 2 / Pico 2 W** | Dual ARM Cortex-M33 (150 MHz) | PIO0 DShot150..1200, PIO1 CRSF RX, PIO2 Auto-SPI IMU burst DMA, CYW43439 Wi-Fi (MSP TCP 5760). | Real-time flight control loop (8 kHz) & PIO actuator engine |
| **QMTECH Zynq-7020 (XC7Z020)** | Dual ARM Cortex-A9 (667–800 MHz) + Artix-7 FPGA (85K logic cells) | Single-cycle 64-byte parallel AXI-HP DMA mailboxes, multi-IMU hardware voting, zero-CPU bus offload. | High-throughput FPGA DMA bridge & sensor coprocessor |
| **ESP32-P4-WIFI6 (Kit A / Slim)** | Dual-Core RISC-V HP (400 MHz) + Single-Core LP (40 MHz) | 2-lane MIPI-CSI (120 fps optical flow ISP), high-speed SPI/DMA IMU, 802.11ax Wi-Fi 6 (>50 Mbps CTF stream). | High-performance vision pipeline & wireless telemetry companion |
| **Linux Desktop SITL** | x86_64 / ARM64 Linux Host | 6-DOF multicopter dynamics simulation, TCP 5760 MSP Configurator interface, UDP telemetry stream. | Software-in-the-Loop simulation & testing |

---

## 6. Verification & Quality Assurance

The validation pipeline verifies numerical accuracy, timing constraints, and system integration:

1. **Unit Test Suite** (`build/run_unit_tests`):
   - CppUTest test groups validating mathematical operations, filter attenuation, state transitions, and state machines.

2. **Submodule Differential Tests** (`build/submodule_differential_test`):
   - Compares C++20 output against upstream C functions in `external/inav` and `external/betaflight`.

3. **Scheduler Benchmark** (`build/scheduler_benchmark`):
   - Measures loop execution latency, jitter, throughput, and validates zero dynamic heap allocation in the flight loop.

4. **Full-Stack Mission Parity Test** (`build/full_stack_parity_test`):
   - Runs simulated 60-second autonomous missions comparing full state trajectories between C and C++20 implementations.

5. **Hardware Diagnostic Harness** (`build/pico2_hw_test`):
   - Hardware register validation, loopback tests, and peripheral verification.

---

## 7. Build Instructions & Usage

### Prerequisites
- GCC / Clang with C++20 support
- CMake 3.20+
- Ninja or Make
- Python 3

### Building & Running on Linux Host (SITL & Cubie A5E)

#### Primary Workflow (from `flight` workspace root)
```bash
# Configure, build, and run the complete SITL test suite
cmake --workflow --preset sitl
```

#### Standalone Build
```bash
# 1. Configure and build all host targets (SITL, test suites, benchmarks, SBC binary)
cmake -B build -DCMAKE_BUILD_TYPE=Release -DABSTRACTX_PATH=<path/to/AbstractX>
cmake --build build -j$(nproc)

# 2. Run automated validation pipeline
python3 tools/run_all_validations.py

# 3. Run individual test binaries
./build/run_unit_tests
./build/submodule_differential_test
./build/scheduler_benchmark
./build/full_stack_parity_test

# 4. Run SITL simulator
./build/inav_abstractx_sitl

# 5. Run Cubie A5E SBC flight executable
./build/inav_linux_sbc
```

### Running on the Cubie A7Z

The E902 firmware is `src/target/cubie_e902`; the Linux program is `inav_linux_sbc`, built for AArch64. On the board, as root:

```bash
# Start the sensor program on the E902 (the file is in /lib/firmware)
echo inav_e902.elf > /sys/class/remoteproc/remoteproc0/firmware
echo start > /sys/class/remoteproc/remoteproc0/state

# Start INAV on core 7 and print one status line a second
./inav_linux_sbc --core 7 --stats --link shm
```

| `--link` | Needs | Latest sample with 7 cores busy |
| :--- | :--- | :--- |
| `shm` | the `mbox-shmem` kernel driver and its device-tree overlay | 0.25 ms |
| `rpmsg` (default) | nothing extra | 3.1 ms |

Neither lost a sample (4 kHz, 3 runs of 39 s each). Stop INAV before the E902: Linux 7.1 can crash if its RPMsg channel goes away
while a program is closing it. INAV Configurator connects to the board's address, TCP port 5760.

### Building RP2350 Pico 2 / Pico 2 W Firmware

```bash
# Configure and build Pico 2 W firmware (.uf2 / .elf)
cmake -B build_pico2w -DPICO_BOARD=pico2_w -DCMAKE_BUILD_TYPE=Release -DABSTRACTX_PATH=<path/to/AbstractX>
cmake --build build_pico2w -j$(nproc)
```

### Building ESP32-P4-WIFI6 Firmware

```bash
# Configure and build ESP32-P4 firmware via ESP-IDF / CMake
cmake -B build_esp32p4 -DESP_PLATFORM=1 -DIDF_TARGET=esp32p4 -DCMAKE_BUILD_TYPE=Release -DABSTRACTX_PATH=<path/to/AbstractX>
cmake --build build_esp32p4 -j$(nproc)
```

### Diagnostic & Bench Utilities

```bash
# Flight controller bench diagnostic dashboard
python3 tools/gui_fc_bench_dashboard.py

# Interactive pre-flight sensor calibration wizard
python3 tools/guided_calibration_and_setup.py

# Blackbox CTF log decoder & CSV converter
python3 tools/ctf_to_blackbox.py
```

---

## 8. Documentation Index

- [`docs/inav.md`](docs/inav.md): Upstream INAV original documentation, setup instructions, and feature guide.
- [`docs/TARGET_HARDWARE_PLATFORMS.md`](docs/TARGET_HARDWARE_PLATFORMS.md): Detailed hardware architecture and zero-loop AbstractX execution model across Cubie A5E, Pico 2 W, QMTECH Zynq-7020, and ESP32-P4.
- [`docs/INAV_PORTING_MASTER_PLAN.md`](docs/INAV_PORTING_MASTER_PLAN.md): Persistent subsystem porting checklist and upstream mapping tracker.
- [`docs/ENGINEERING_LOG.md`](docs/ENGINEERING_LOG.md): Architectural decisions, hardware facts, and engineering change chronicle.
- [`CLAUDE.md`](CLAUDE.md): Multi-agent pairing guide, build/test commands, and safety rules for Claude Code.
- [`.agents/skills/`](.agents/skills/): Antigravity / agy skills (`inav-parity-validation`, `engineering-log`).
- [`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md): System architecture, coroutine execution model, TLP bus protocol, and memory layouts.
- [`docs/HARDWARE_DRIVERS.md`](docs/HARDWARE_DRIVERS.md): Peripheral driver catalog and coroutine lifecycle.
- [`docs/TARGET_PICO2.md`](docs/TARGET_PICO2.md): RP2350 board layout, PIO allocation, and pin assignments.
- [`docs/PICO2W_WIRING_AND_SETUP.md`](docs/PICO2W_WIRING_AND_SETUP.md): Wiring diagram, hardware setup, and flashing guide for Pico 2 W.
- [`docs/BUILD_GUIDE.md`](docs/BUILD_GUIDE.md): Cross-compilation toolchain and SDK setup.
- [`docs/BLACKBOX_LOGGING.md`](docs/BLACKBOX_LOGGING.md): CTF binary logging specification and extraction.
- [`docs/CONFIGURATOR_AND_MSP.md`](docs/CONFIGURATOR_AND_MSP.md): INAV Configurator TCP/UART setup and MSP protocol integration.
- [`docs/FLIGHT_ESTIMATION_AND_CONTROL.md`](docs/FLIGHT_ESTIMATION_AND_CONTROL.md): Mathematical formulations for estimators and controllers.
- [`docs/FIRST_FLIGHT_MAIDEN_CHECKLIST.md`](docs/FIRST_FLIGHT_MAIDEN_CHECKLIST.md): Maiden flight procedures and safety checklist.
- [`docs/CALIBRATION_SETUP_AND_PREFLIGHT_GUIDE.md`](docs/CALIBRATION_SETUP_AND_PREFLIGHT_GUIDE.md): Sensor calibration and pre-flight field checklist.
- [`docs/SITL_SIMULATOR.md`](docs/SITL_SIMULATOR.md): 6-DOF Software-in-the-Loop simulator configuration.
- [`docs/TESTING_AND_VALIDATION.md`](docs/TESTING_AND_VALIDATION.md): Test suite architecture and differential validation harness.
- [`LICENSE.md`](LICENSE.md): GNU General Public License v3.0 text and upstream attribution.



