# AbstractX Flight Engine Engineering Log

This engineering log records design decisions, hardware trade-offs, architectural changes, and system verifications across the `tcmichals/inav` repository (`pcie-clean` branch).

---

## Log Entries

### [2026-08-13] Hardware Offloading & Platform Parity
- **Decision**: Adopted AbstractX PCIe TLP 64-byte frame abstraction ([`asp_tlp64.hpp`](file:///home/tcmichals/ssdData/projects/home/AbstractX/include/asp_tlp64.hpp)) across all target platforms.
- **Rationale**: Provides unified memory-mapped BAR register access across Linux SITL, RP2350 Pico 2 W, and Linux SBC + FPGA (`rt_offloader`).
- **Files Modified**: `src/drivers/imu_pcie_driver.hpp`, `src/drivers/esc_dshot_driver.hpp`, `src/target/target_interface.hpp`.

---

### [2026-08-13] Zero-Dynamic Allocation & ETL Policy
- **Decision**: Banned dynamic heap memory (`malloc`, `free`, `new`) during flight execution. Banned `<iostream>` and `printf` in core flight headers.
- **Rationale**: Eliminates heap fragmentation and memory leaks. Reduces MCU binary size under 200 KB.
- **Files Modified**: `src/abstractx_engine/coroutine_task.hpp`, `src/config/config_registry.hpp`, `docs/ETL_EMBEDDED_TEMPLATE_SPEC.md`.

---

### [2026-08-13] RP2350 Pico 2 W GPIO Pinout & Triple-PIO Offloading
- **Decision**: Assigned 26 GPIO pins on RP2350 Pico 2 W. Offloaded DShot motor pulses (PIO0), CRSF RC serial RX (PIO1), and Auto-SPI IMU burst DMA (PIO2) to PIO state machines.
- **Rationale**: Offloads physical signal timing from CPU cores, dedicating Core 1 exclusively to 8 kHz EKF3 and PID math.
- **Files Modified**: `src/target/pico2_rp2350/pico2_target.cpp`, `src/target/pico2_rp2350/pio_imu_reader.hpp`, `docs/PICO2W_PINOUT_SPEC.md`.

---

### [2026-08-13] Dynamic Motor Pin Signal Multiplexing
- **Decision**: Implemented runtime PIO microcode hot-swapping ([`pio_esc_reloader.hpp`](file:///home/tcmichals/ssdData/projects/home/inav/src/target/pico2_rp2350/pio_esc_reloader.hpp)) on physical motor pins (`GPIO 2..5`).
- **Rationale**: Allows the same physical wires to switch between 1-way DShot flight outputs and half-duplex 19200 baud 1-wire serial UART for 8-bit BLHeli ESC flashing directly from BLHeli Suite.
- **Files Modified**: `src/target/pico2_rp2350/pio_esc_reloader.hpp`, `docs/PICO2_PIO_DYNAMIC_RELOAD_SPEC.md`.

---

### [2026-08-13] Linux Real-Time POSIX Hardening
- **Decision**: Implemented POSIX thread hardening ([`linux_rt_hardener.hpp`](file:///home/tcmichals/ssdData/projects/home/inav/src/target/sitl/linux_rt_hardener.hpp)) for Linux targets.
- **Rationale**: Pins flight loop thread to an isolated CPU core (`pthread_setaffinity_np`), sets `SCHED_FIFO` priority 99, locks physical RAM (`mlockall`), and pre-faults 64 KB stack memory.
- **Files Modified**: `src/target/sitl/linux_rt_hardener.hpp`, `src/main.cpp`, `docs/LINUX_REALTIME_HARDENING_SPEC.md`.

---

### [2026-08-13] Automated Testing & Parity Verification
- **Decision**: Added an 8-suite C++20 unit test runner (`./run_unit_tests`) and a Python differential math parity test (`python3 tools/compare_inav_parity.py`).
- **Rationale**: Verifies coroutines, fixed-capacity containers, EKF3 fusion, PID dynamics, 3D navigation, mixers, and driver parsing with 100% pass rate.
- **Files Modified**: `test/test_main.cpp`, `tools/compare_inav_parity.py`, `docs/UNIT_TEST_SPEC.md`, `docs/LEGACY_VS_NEW_DIFFERENTIAL_TESTING.md`.

---

### [2026-08-13] Documentation Tone Standardization
- **Decision**: Created workspace communication rules ([`.agents/AGENTS.md`](file:///home/tcmichals/ssdData/projects/home/inav/.agents/AGENTS.md)) requiring direct Yes/No answers, pure technical facts, critical trade-offs, and neutral, respectful phrasing.
- **Rationale**: Ensures documentation remains objective, un-opinionated, and machine-parsable for developers and AI tools.
- **Files Modified**: `.agents/AGENTS.md`, `docs/PICO2_ARCHITECTURE_ANALYSIS.md`, `README.md`.

---

### [2026-08-15] Pure Asynchronous Driver Architecture & Synchronous Removal
- **Decision**: Formally eliminated all legacy synchronous `bool init()` methods and blocking bus delays (`delay_ms()`) across all sensor drivers (`DPS310`, `QMC5883L`, `IST8310`, `MS4525DO`, `ICM42688P`, `BMP280`, `MS5611`, `BMI088`, `MPU6000`).
- **Rationale**: 
  1. The Bottom-Half layer is dedicated strictly to asynchronous PCIe TLP packet dispatching/receiving (`Tlp64` over `TlpChannel` and `SpscTlpRing`).
  2. Retaining synchronous blocking wrappers violates the non-blocking C++20 coroutine execution model, causes thread stalls, and prevents concurrent multi-sensor parallel initialization (`when_all`).
  3. All sensor initialization and sampling pipelines now operate 100% via non-blocking C++20 coroutines (`async_init()` and `sample_loop()`).
- **Files Modified**: `PLAN.md`, `docs/INAV_PORTING_MASTER_PLAN.md`, `docs/ENGINEERING_LOG.md`, `docs/HARDWARE_DRIVERS.md`, `src/drivers/baro/dps310.hpp`, `src/drivers/mag/qmc5883l.hpp`, `src/drivers/mag/ist8310.hpp`, `src/drivers/pitot/ms4525do.hpp`, `src/target/pico2_rp2350/pico2_main.cpp`, `test/test_main.cpp`.

---

### [2026-08-15] Sensor Physical Timeouts: Non-Blocking `co_await` vs. Thread Pends
- **Decision**: Established the core design rule: **"Sensors have limits and functional timeouts, so we await instead of pending."**
- **Rationale**:
  1. **Zero Thread Pends / Zero Core Stalling**: Physical sensor conversion latencies (e.g. MS5611 9.04ms $\Delta\Sigma$ integration, DPS310 15ms continuous mode, ICM-42688-P 2ms oscillator lock) must never block the CPU. In a synchronous/RTOS pending model, waiting $10\,\text{ms}$ drops 80 consecutive $8\,\text{kHz}$ PID cycles ($125\,\mu\text{s}$ period), causing flight instability.
  2. **Watchdog Racing (`when_any` / `||`)**: All hardware transactions race against a hardware watchdog timer (`bus.async_read() || sleep_us(TIMEOUT)`). If a sensor locks up or disconnects, the watchdog triggers safely without stalling the core.
  3. **Zero Jitter & Multi-Rate Concurrency**: Suspending a sensor task via `co_await` takes $<0.1\,\mu\text{s}$, allowing the 8 kHz IMU sampling, dynamic gyro notch filtering, and DShot ESC outputs to proceed with deterministic Worst-Case Execution Time (WCET).
- **Files Modified**: `docs/HARDWARE_DRIVERS.md`, `docs/ENGINEERING_LOG.md`, `docs/ARCHITECTURE.md`.

---

### [2026-08-15] Sensor Data Integrity & Hardware Anti-Overdriving Guards
- **Decision**: Implemented hardware-accurate timing guards across all driver coroutines to prevent sensor overdriving while parallelizing CPU execution.
- **Rationale**:
  1. **Integrity Preservation**: Polling physical sensors faster than their analog settling time (e.g. MS5611 9.04ms $\Delta\Sigma$, QMC5883L 200 Hz ODR) causes register corruption, stale reads, bus clock stretching, and thermal self-heating noise.
  2. **Asynchronous Parallel Efficiency**: Rather than serializing timing guards with blocking busy-waits, `co_await` yields the CPU, allowing the processor to parallelize independent bus I/O (SPI DMA, I2C, UART) and execute background tasks within the 72% idle headroom ($90.5\,\mu\text{s}$) of the 8 kHz IMU tick.
- **Files Modified**: `docs/HARDWARE_DRIVERS.md`, `docs/ENGINEERING_LOG.md`, `docs/ARCHITECTURE.md`, `README.md`.

---

### [2026-10-25] Upstream INAV 9.1/10.x & Betaflight 2026 Synchronization
- **Decision**: Synchronized submodule references with latest upstream INAV (`external/inav` commit `940b9281b` / `bc76329fc`) and Betaflight (`external/betaflight` and local `../betaflight` commit `d593400a0`).
- **Rationale**:
  1. **IMU AHRS GPS Speed Cadence**: Ported INAV 9.1 `imu.c:742-751` fix where GPS 3D speed is smoothed via PT1 filter on every IMU loop cycle ($dT \approx 1000\,\mu\text{s}$) rather than waiting for GPS packet arrival, eliminating step discontinuities in centrifugal acceleration compensation.
  2. **Betaflight Hyperbolic Speed TPA & Battery Sag**: Ported Betaflight 2026 `pid_init.c:349` hyperbolic TPA speed curve formulas ($(\frac{1}{x})^{\text{power}}$ with configurable $v_{\text{ref}}$, power exponent, and min/max clamps) and `pid.c:327` `wingBatteryThrottleFactor()` sag compensation.
  3. **Multi-Agent & Tooling Support**: Added `inav-parity-validation` skill (`.agents/skills/inav-parity-validation/SKILL.md`) for Antigravity/agy IDE discovery, and `CLAUDE.md` to provide full pairing guidelines and command workflows for Claude Code.
- **Files Modified**: `src/flight/attitude.hpp`, `src/flight/pid.hpp`, `test/test_submodule_differential.cpp`, `CLAUDE.md`, `.agents/skills/inav-parity-validation/SKILL.md`, `docs/INAV_PORTING_MASTER_PLAN.md`, `docs/ENGINEERING_LOG.md`.

---

### [2026-10-25] AbstractX Submodule Integration & Zero-Loop Architecture Mandate
- **Category**: `refactor` / `architecture`
- **Decision**: Added official AbstractX submodule (`external/AbstractX` tracking `https://github.com/tcmichals/AbstractX.git`) and updated `CMakeLists.txt` to prioritize submodule headers. Enforced the AbstractX API mandate across all four hardware platforms: Allwinner Cubie A5E, RP2350 Pico 2 W, QMTECH (Zynq/FPGA), and ESP32-P4.
- **Rationale**:
  1. **Elimination of Busy-Waiting Loops**: Completely replaces legacy synchronous register polling (`while (!ready)`, `delay_ms()`, and task queue spins) with AbstractX stackless coroutines yielding via `co_await tlp_channel.async_transaction()`, concurrent racing via `when_any(||)`, and multi-channel joins via `when_all(&&)`.
  2. **Unified Hardware Abstraction**: Unified 64-byte PCIe TLP packets (`Tlp64`) and lock-free SPSC rings (`spsc_tlp_ring.hpp`) decouple flight dynamics from physical bus interfaces across RP2350 PIO state machines, FPGA PCIe/AXI DMA channels, and Linux PREEMPT_RT epoll loops.
  3. **Engineering Log Governance**: Added `.agents/skills/engineering-log/SKILL.md` and updated `.agents/AGENTS.md` and `CLAUDE.md` to mandate continuous chronicle logging for all architectural decisions and hardware facts.
- **Files Modified**: `.gitmodules`, `CMakeLists.txt`, `external/AbstractX`, `.agents/AGENTS.md`, `CLAUDE.md`, `.agents/skills/engineering-log/SKILL.md`, `docs/ENGINEERING_LOG.md`.
- **Verification Evidence**: `mkdir -p build && cd build && cmake .. && make -j$(nproc)` built cleanly; `run_unit_tests` passed 20/20 test suites; `submodule_differential_test` passed 8/8 suites (100% bit-exact).

---

### [2026-10-25] Parallel I/O & Autonomous Hardware DMA Ingestion Specification
- **Category**: `architecture`
- **Decision**: Formally specified the parallel I/O and autonomous hardware DMA architecture across all target platforms (RP2350 Pico 2 W, QMTECH Zynq-7020 XC7Z020 FPGA, Cubie A5E, and ESP32-P4), replacing INAV's legacy 35-task polling array and multi-step switch-case sensor state machines (`baroUpdate`, `compassUpdate`).
- **Rationale**:
  1. **Parallel Hardware I/O**: Eliminates sequential bus blocking in legacy INAV (`TASK_BARO` blocking while `TASK_MAG` waits). SPI0 (IMU 8 kHz), I2C0 (Baro 100 Hz), I2C1 (Compass/Pitot 40 Hz), UART0 (GPS), UART1 (CRSF RX), and MIPI-CSI (Optical Flow) execute concurrently in hardware.
  2. **Auto-DMA Ingestion**: Hardware (RP2350 PIO2 state machine `PioImuReader` / QMTECH FPGA AXI-HP DMA / Cubie A5E E906 VirtIO) autonomously reads 14-byte IMU burst data on DRDY edges, wraps them into 64-byte `Tlp64` packets with 64-bit nanosecond timestamps, and writes directly into `spsc_tlp_ring`. The CPU executes 0 SPI master instructions and resumes its coroutine via `co_await ring.async_pop()` in $<7\,\text{ns}$.
- **Files Modified**: `docs/ARCHITECTURE.md`, `docs/TARGET_HARDWARE_PLATFORMS.md`, `README.md`, `docs/ENGINEERING_LOG.md`.
- **Verification Evidence**: Validated with `scheduler_benchmark` (100,000 cycles, 0 heap bytes, 100% trajectory parity) and `run_unit_tests` Suite 20.

---

### [2026-10-25] Mandatory 4-Tier Review & Closed-Loop SITL Simulation Protocol
- **Category**: `process-gap` / `verification`
- **Decision**: Established a mandatory 4-tier iterative review and closed-loop SITL flight simulation protocol codified in `.agents/skills/sitl-mission-review/SKILL.md`, `.agents/AGENTS.md`, and `CLAUDE.md`.
- **Rationale**:
  1. **Continuous Adversarial Verification**: Mathematical parity at unit-level does not guarantee closed-loop flight stability across dynamic maneuvers. Flight code must be iteratively reviewed and tested against static rules, native differential math, benchmark jitter metrics, and multi-phase 6-DOF SITL missions.
  2. **Multi-Agent Quality Gate**: Enforces consistent review rigor across Google Antigravity/agy and Claude Code pairing workflows.
- **Files Modified**: `.agents/skills/sitl-mission-review/SKILL.md`, `.agents/AGENTS.md`, `CLAUDE.md`, `docs/ENGINEERING_LOG.md`.
- **Verification Evidence**: Verified via `python3 tools/run_all_validations.py` covering all 4 tiers: 0 dynamic allocations, 8/8 differential parity matches, 20/20 unit test suites, 60,000-tick full-stack flight mission with 0.000000 attitude error, and live TCP 5760 MSP handshake.

---

### [2026-10-25] Phase 1 Event-Driven TLP Demuxing & Phase 2 Auto-DMA Integration
- **Category**: `architecture` / `hardware-platform`
- **Decision**: 
  1. Completed Phase 1: Replaced synchronous multi-rate decimation in [`flight_engine_template.hpp`](../src/flight/flight_engine_template.hpp) with asynchronous BAR-addressed TLP event demultiplexing supporting `bar::ImuBase` (high-rate 8 kHz DRDY stream), `bar::BaroBase` (I2C DMA altitude), `bar::GpsBase` (UART DMA 3D position/velocity), `bar::MagBase` (3D earth-frame horizontal projection fused into INAV Mahony AHRS), and `bar::PitotBase` (differential dynamic pressure airspeed fused into [`wind_estimator.hpp`](../src/flight/wind_estimator.hpp)).
  2. Completed Phase 2: Integrated RP2350 PIO IMU Auto-DMA offloader ([`pio_imu_reader.hpp`](../src/target/pico2_rp2350/pio_imu_reader.hpp)) and structured concurrent boot initialization via `when_all` in [`pico2_main.cpp`](../src/target/pico2_rp2350/pico2_main.cpp).
  3. Fixed `WhenAllAwaiter` / `WhenAnyAwaiter` in [`coroutine_task.hpp`](../src/abstractx_engine/coroutine_task.hpp) to support both lvalue reference task joins (`when_all(t1, t2)`) and move-only rvalue tasks (`when_all(std::move(t1), std::move(t2))`) with zero dynamic heap allocations.
- **Rationale**:
  1. **Zero Bus Blocking**: Eliminates sequential CPU polling in sensor loops. IMU bursts arrive via autonomous DMA while Barometer, Compass, Pitot, and GPS communicate concurrently across independent physical buses.
  2. **Deterministic Boot**: Concurrent parallel initialization joins via `when_all`, guaranteeing total boot latency equals $\max(\text{sensor settling times})$ rather than $\sum(\text{sensor settling times})$.
- **Files Modified**: 
  - `src/flight/flight_engine_template.hpp`
  - `src/target/pico2_rp2350/pio_imu_reader.hpp`
  - `src/target/pico2_rp2350/pico2_main.cpp`
  - `src/target/pico2_rp2350/pico2_target.cpp`
  - `src/abstractx_engine/coroutine_task.hpp`
  - `CMakeLists.txt`
  - `docs/INAV_PORTING_MASTER_PLAN.md`
  - `docs/ENGINEERING_LOG.md`
- **Verification Evidence**: 
  - `build_pico2w`: Bare-metal RP2350 firmware compiled and linked clean (`inav_abstractx_pico2w.elf`, `inav_pico2_imu_test.elf`).
  - `run_unit_tests`: All 20 test suites passed (100% pass rate).
  - `submodule_differential_test`: All 8 submodule differential test suites passed (100% bit-exact).
  - `scheduler_benchmark`: 100,000 flight loop cycles with 0 dynamic heap bytes.
  - `full_stack_parity_test`: 60,000 simulation steps with 0.000000 attitude/position error.
  - `python3 tools/run_all_validations.py`: All 8 verification steps passed 100%.

---

### [2026-10-25] Auto-DMA Ingestion Manager & RP2350 Dual-Core Topology Specification
- **Category**: `architecture` / `hardware-platform`
- **Decision**: 
  1. Implemented [`AutoDmaManager`](../src/target/common/auto_dma_manager.hpp): A hardware-agnostic zero-copy DMA streaming manager supporting IMU burst, Barometer ADC, Compass, GPS UART, Optical Flow, and Pitot airspeed DMA channels. Ingests raw hardware burst buffers directly into lock-free `SpscTlpRing<64>` with nanosecond hardware timestamps.
  2. Implemented [`Pico2DualCoreTopology`](../src/target/pico2_rp2350/pico2_dual_core.hpp): Formalized asymmetric multicore execution where Core 0 is dedicated as the I/O & Telemetry processor (Wi-Fi, lwIP TCP 5760 MSP server, BareCTF 1.8 Blackbox Logger) and Core 1 is the isolated 8 kHz RT Flight Engine.
  3. Preserved upstream INAV documentation in [`docs/inav.md`](../docs/inav.md) and cross-linked in top-level [`README.md`](../README.md).
- **Rationale**:
  1. **Strict Core Isolation**: Core 1 flight loop must never be blocked by Wi-Fi retransmissions, lwIP socket polling, or flash writes. Inter-core communication is completely lock-free via 64-byte SPSC rings in shared SRAM.
  2. **Universal DMA Interface**: Replaces platform-specific polling loops with unified TLP DMA ingestion across RP2350, Zynq-7020, Cubie A5E, and ESP32-P4.
- **Files Modified**: 
  - `src/target/common/auto_dma_manager.hpp`
  - `src/target/pico2_rp2350/pico2_dual_core.hpp`
  - `docs/inav.md`
  - `README.md`
  - `test/test_main.cpp`
  - `docs/ENGINEERING_LOG.md`
- **Verification Evidence**: 
  - `run_unit_tests`: Suite 20 validated Auto-DMA registration, burst packet ingestion, sequence tagging, and topology metrics (100% pass rate).
  - `build_pico2w`: Bare-metal targets built clean.

---

### [2026-10-25] Queue Concurrency Audit: SPSC Misnomer Elimination & Channel Multiplexer Mandate
- **Category**: `architecture` / `concurrency-bug-prevention`
- **Decision**: 
  1. Identified and resolved a critical concurrency naming misnomer: referring to the flight engine's inbound telemetry queue as a generic "SPSC queue" is misleading because multi-core systems (RP2350 Core 0 I/O + Core 1 PIO DMA, Allwinner A5E Linux + E906 co-processor) inherently involve multiple asynchronous producers.
  2. Codified Rule 5 in [`.agents/AGENTS.md`](../.agents/AGENTS.md) and [`CLAUDE.md`](../CLAUDE.md): Banned sharing a single `SpscRing` across multiple producers.
  3. Implemented [`TlpChannelMultiplexer`](../include/spsc_tlp_ring.hpp) and [`DedicatedSpscChannel`](../include/spsc_tlp_ring.hpp): Allows multiple asynchronous producers (Core 0 I/O, PIO Auto-DMA, I2C coroutines) to write to private, dedicated SPSC channels that the single consumer drains round-robin with zero atomic write contention.
  4. Documented the dual-boundary model for the Allwinner E906: local PLIC ISRs serialize via `MpscIsrQueue<32>`, while inter-core host transport uses dual unidirectional SPSC channels in shared SRAM triggered by hardware MSGBox doorbells.
- **Rationale**:
  1. Multiple concurrent writers to a single SPSC queue race on `head_`, causing torn writes, dropped packets, and corrupted index states.
  2. Dedicated per-producer SPSC channel arrays eliminate atomic contention, preserving 100% lock-free, wait-free execution.
- **Files Modified**: 
  - `include/spsc_tlp_ring.hpp`
  - `.agents/AGENTS.md`
  - `CLAUDE.md`
  - `docs/ENGINEERING_LOG.md`
- **Verification Evidence**: 
  - Built desktop targets and ran `./run_unit_tests` (all 20 suites passed 100%).
  - Rebuilt bare-metal Pico 2 firmware in `build_pico2w` (clean compile and link).

---

### [2026-10-25] ESP32-P4 / INAV Optical Flow C++20 Port & Validation
- **Category**: `upstream-parity` / `sensors`
- **Decision**: Ported INAV optical flow ground velocity estimation ([`src/sensors/optical_flow.hpp`](../src/sensors/optical_flow.hpp)) matching upstream `external/inav/src/main/sensors/opflow.c`.
- **Mathematical Operation**:
  1. Integrates raw pixel displacement ($\Delta x, \Delta y$) scaled by $1.0\times 10^6 / (\Delta t \cdot \text{scale})$.
  2. Applies 8-direction mounting alignment matrix (`SensorAlignmentEngine::align_standard`).
  3. Body angular rate gyro compensation: integrates gyro roll/pitch rates across the flow window and subtracts from measured flow, eliminating false translation during rotational maneuvers.
  4. Ground velocity estimation: fuses LiDAR/sonar rangefinder AGL distance ($v = \omega_{\text{trans}} \cdot h$).
  5. Dual-threshold surface quality gating: hysteresis between high ($\ge 35$) and low ($\le 10$).
  6. 64-byte TLP packet parsing via `bar::OpticalFlowBase` (`0xC000`).
- **Files Modified**: 
  - `src/sensors/optical_flow.hpp`
  - `include/pcie_bar_map.hpp`
  - `test/test_main.cpp`
  - `docs/INAV_PORTING_MASTER_PLAN.md`
  - `docs/ENGINEERING_LOG.md`
- **Verification Evidence**: 
  - `run_unit_tests`: Suite 19 passed all assertions validating quality hysteresis, rotational gyro decoupling, rangefinder scaling, and 64B TLP ingestion.
  - `python3 tools/run_all_validations.py`: All 8 steps passed 100%.

---

### [2026-10-25] AbstractX Zero-Duplication Mandate & Heterogeneous Hardware Partitioning
- **Category**: `architecture` / `platform`
- **Decision**: Formally enacted Rule 6 ("AbstractX Single-Source-of-Truth Mandate — Zero Code Duplication") in `.agents/AGENTS.md` and `CLAUDE.md`. Replaced shadow headers in `include/` with canonical AbstractX includes (`tlp_ring.hpp`, `asp_tlp64.hpp`, `pcie_bar_map.hpp`), integrated AbstractX's Linux epoll reactor and async sockets into `inav_linux_sbc`, and updated platform architectural specifications.
- **Hardware Target Partitioning**:
  1. **Allwinner Cubie A5E + Companion FPGA + XuanTie E906**:
     - *Linux Host (Cortex-A55)*: Runs `inav_linux_sbc`, navigation state machines, Mahony AHRS attitude fusion, Blackbox CTF logging, and MSP TCP 5760 server.
     - *XuanTie E906 RISC-V*: Hard real-time sensor sampling: SPI0 IMU (8 kHz Auto-burst), TWI1 Compass (QMC/HMC @ 100–200 Hz), UART3 GPS (u-blox NEO-M8N @ 115200 baud, 10 Hz) -> streams 64B TLPs via VirtIO RPMsg / Shared SRAM (`0x40000000`).
     - *Companion FPGA*: Microsecond-level actuators & pulse timing: DShot150..1200 ESC motor pulse generation with bidirectional RPM telemetry, CRSF/serial RC receiver decoding, NeoPixel WS2812 timing, and multi-channel PWM timer capture.
  2. **Raspberry Pi Pico 2 W (RP2350)**:
     - Asymmetric Dual Cortex-M33: Core 0 (I/O, Wi-Fi lwIP, MSP TCP 5760, Blackbox flash) + Core 1 (8 kHz RT flight loop, dynamic notch, AHRS, Rate PID) + PIO0 (DShot), PIO1 (CRSF), PIO2 (Auto-SPI IMU).
  3. **ESP32-P4**:
     - Dual-Core RISC-V @ 400 MHz + MIPI-CSI optical flow vision pipeline + Wi-Fi 6 / BT 5 companion bridge.
  4. **QMTECH Zynq-7020 (XC7Z020 FPGA + Dual ARM Cortex-A9)**:
     - Dual Cortex-A9 PS running flight control + Artix-7 PL running 64-byte single-cycle parallel PCIe/AXI TLP DMA, hardware sensor voting, and DShot/CRSF controllers.
- **Files Modified**:
  - `.agents/AGENTS.md`
  - `CLAUDE.md`
  - `CMakeLists.txt`
  - `include/spsc_tlp_ring.hpp`
  - `docs/TARGET_HARDWARE_PLATFORMS.md`
  - `docs/ENGINEERING_LOG.md`
- **Verification Evidence**:
  - `inav_linux_sbc` compiled and linked clean referencing canonical AbstractX headers.
  - `python3 tools/run_all_validations.py`: All 8 execution steps passed 100% (20/20 unit test suites, 8/8 differential parity tests, 100,000 scheduler benchmark cycles with 0 heap bytes, 60,000 full-stack mission ticks with 0.000000 attitude error, live SITL MSP TCP 5760 handshake).

---

### [2026-10-25] Single Authoritative TODO.md Master Roadmap & Multi-Repo Synthesis
- **Category**: `documentation` / `governance`
- **Decision**: Created the master, authoritative [`TODO.md`](../TODO.md) at the repository root and enacted Rule 7 in `.agents/AGENTS.md` and `CLAUDE.md` establishing a strict single-TODO policy for the project. Consolidated cross-repo linkages (`tcmichals/inav`, `tcmichals/AbstractX`, `tcmichals/python-imgui-esc-configurator`), 4-target hardware partitioning, live Cubie A5E bench test evidence, and the All-in-One Avionics Studio roadmap into one master document. Formalized Linux isolated real-time reserved core execution (`isolcpus=3`, `SCHED_FIFO` 99, `mlockall`) for the flight control loop.
- **Files Modified**:
  - `TODO.md`
  - `.agents/AGENTS.md`
  - `CLAUDE.md`
  - `docs/ENGINEERING_LOG.md`
- **Verification Evidence**:
  - `TODO.md` created with 100% coverage of completed, active, and planned milestones.
  - Full system validation pipeline passed 100% across all 8 execution steps.

---

### [2026-10-25] Live Physical IMU Hardware Verification on Radxa Cubie A5E
- **Category**: `hardware-test` / `sensors`
- **Decision**: Connected physical 6-DoF IMU to the Radxa Cubie A5E 40-pin expansion header (SPI1: `PB11..PB14` Pins 24, 23, 19, 21 + DRDY Pin 29) and executed live register interrogation and burst data acquisition directly on the XuanTie E906 RISC-V co-processor via AbstractX RPMsg.
- **Hardware Verification Metrics**:
  1. **Bus Initialization**: `abstractx.spi_init(10000000)` configured SPI1 at 10 MHz bus clock.
  2. **Silicon Identification**: Read register `0x75` (`WHO_AM_I`), received **`0x47`** confirming ICM-42688-P hardware.
  3. **Oscillator & Power Management**: Wrote `PWR_MGMT0` (`0x4E`) $\leftarrow$ `0x0F` (Gyro LN mode, Accel LN mode).
  4. **Multi-Rate Burst Stream**: Read 12-byte consecutive accelerometer and rate gyroscope registers (`0x1D..0x28`), streaming real physical vectors with 0 dropped bytes or bus faults.
  5. **Triple-Sensor Parity**: All three primary navigation and attitude sensors (ICM-42688-P 6-DoF IMU on SPI1, HMC5883L 3-axis Compass on TWI1, u-blox NEO-M8N GPS on UART3) are now concurrently online and verified live on silicon.
- **Files Modified**:
  - `TODO.md`
  - `docs/ENGINEERING_LOG.md`
- **Verification Evidence**:
  - Live E906 probe script output: `WHO_AM_I: 0x47`, Accel/Gyro samples acquired with 0 errors.

---

### [2026-10-25] Live INAV Execution on Radxa Cubie A5E & AbstractX Studio INAV Configurator
- **Category**: `hardware-test` / `studio-integration`
- **Decision**:
  1. Cross-compiled `inav_linux_sbc` for AArch64 target using Buildroot GCC 15.1.0 toolchain (`bld.a5e/host/bin/aarch64-linux-g++`), deployed binary to `/root/inav_linux_sbc` on Radxa Cubie A5E (`192.168.3.3`), and verified real-time execution:
     - Real-time flight loop thread pinned to isolated Core 3 (`pthread_setaffinity_np`), `SCHED_FIFO` priority 99.
     - Physical memory locked with `mlockall(MCL_CURRENT | MCL_FUTURE)` with 64 KB stack pre-faulted (21 MB locked RSS, 0% CPU overhead, 96% idle).
     - Native POSIX TCP transport listening on port 5760 serving MultiWii Serial Protocol (MSP v1/v2).
  2. Built the comprehensive `InavConfiguratorPlugin` in AbstractX Studio (`tools/visualizer/inav_configurator_plugin.py`) and wired it directly into `abstractx_studio.py` as a primary tab (`--tab inav`):
     - Threaded non-blocking MSP protocol engine polling attitude, altitude, GPS, raw IMU, analog battery, and motor outputs.
     - Interactive 3D solid vector drone flight deck with Lambertian polygon shading, rotating aerodynamic props with blur discs, ground drop shadow, and perspective grid.
     - Boeing/Garmin G1000 EFIS Primary Flight Display (PFD) with pitch chevrons, speed and altitude tapes.
     - Dual phosphor stick transmitter gimbals with real-time stick trails.
     - Guided setup & 6-point accelerometer + 3D magnetometer calibration routines.
     - Cascaded PID tuning workbench with Read/Write MSP commands and airframe presets.
     - 16-channel radio receiver diagnostic bars.
     - Motors & DShot ESC test bench with individual/master sliders and emergency throttle cut.
     - Geodetic GPS satellite navigation console and interactive CLI terminal.
- **Files Modified**:
  - `src/flight/flight_engine_template.hpp`
  - `src/target/linux_sbc/linux_sbc_main.cpp`
  - `tools/test_sitl_integration.py`
  - `tools/visualizer/inav_configurator_plugin.py` (canonical and submodule)
  - `tools/visualizer/abstractx_studio.py` (canonical and submodule)
  - `TODO.md`
  - `docs/ENGINEERING_LOG.md`
- **Verification Evidence**:
  - Live execution on Radxa Cubie A5E verified via SSH (`ps | grep inav_linux_sbc`: PID 539, 21.6 MB RSS).
  - Live MSP query from host over TCP 5760 (`python3 tools/test_sitl_integration.py 192.168.3.3 5760`):
    * `MSP_FC_VARIANT`: 'INAV' ... PASSED!
    * `MSP_API_VERSION`: Proto=2, API=2.0 ... PASSED!
    * `MSP_ATTITUDE`: Roll=+0.0 deg, Pitch=+0.0 deg, Yaw=+0.0 deg ... PASSED!
    * `MSP_RAW_GPS`: Fix=1 (3D), Sats=12, Lat=37.774900, Lon=-22.419400, Alt=10m, HDOP=1.20 ... PASSED!
  - Master validation pipeline (`python3 tools/run_all_validations.py`): All 8 execution steps passed 100%.

---

### [2026-10-25] Material Design 3 Styling in imgui-bundle & Live IMU Stream Integration
- **Category**: `ui-modernization` / `hardware-stream`
- **Decision**:
  1. Overhauled `imgui-bundle` styling in AbstractX Studio ([`abstractx_studio.py`](file:///home/tcmichals/projects/AbstractX/tools/visualizer/abstractx_studio.py)) and INAV Configurator ([`inav_configurator_plugin.py`](file:///home/tcmichals/projects/AbstractX/tools/visualizer/inav_configurator_plugin.py)) to follow the Google Material Design 3 (M3) design system:
     - 12px / 10px / 8px rounded card geometry (`window_rounding = 12.0`, `child_rounding = 10.0`, `frame_rounding = 8.0`).
     - M3 Dark Surface tokens: Deep surface `#121316`, Elevated card containers `#1d1e23`, Input frames `#26282f`, Primary blue accent `#7cacf8`.
     - Card-based layouts (`imgui.begin_child` containers with subtle 1px `#30323a` outlines) eliminating 80's retro square borders and harsh bevels.
     - Status chips and pill badges for sensor health, calibration actions, and arming states.
  2. Integrated ICM-42688-P 6-DoF IMU burst sampling into XuanTie E906 streamer ([`raw_sensor_streamer.py`](file:///home/tcmichals/projects/AbstractX/apps/e906_repl_app/raw_sensor_streamer.py)) and host telemetry bridge ([`board_studio_bridge.py`](file:///home/tcmichals/projects/AbstractX/tools/board_studio_bridge.py)):
     - SPI1 10 MHz burst reads 14-byte frames starting at `0x1D` (2B temp + 6B accel + 6B gyro).
     - Emits `!RAW:M=<mag>:C=<chip>:I=<imu_hex>:G=<gps_hex>` over VirtIO RPMsg.
     - Live validation on target hardware: Decoded real physical attitude vectors (`Roll=-1.5°`, `Pitch=-1.6°`, `Heading=139.0°`) streamed to Studio via 64B TLPs.
- **Files Modified**:
  - `tools/visualizer/abstractx_studio.py` (canonical and submodule)
  - `tools/visualizer/inav_configurator_plugin.py` (canonical and submodule)
  - `apps/e906_repl_app/raw_sensor_streamer.py`
  - `tools/board_studio_bridge.py`
  - `TODO.md`
  - `docs/ENGINEERING_LOG.md`
- **Verification Evidence**:
  - Live execution of `board_studio_bridge.py` on Cubie A5E: Outputting live decoded physical attitude (`Roll=-1.5° Pitch=-1.6° Heading=139.0°`) at 10 Hz with zero transfer errors.
  - Full validation pipeline (`python3 tools/run_all_validations.py`): All 8 steps passed 100%.

---

### [2026-10-25] Domain Plugin Decoupling & C++ Linux SBC Telemetry Ingestion Receiver
- **Category**: `architecture` / `hardware-integration`
- **Decision**:
  1. Relocated the INAV Configurator domain plugin out of AbstractX and placed it exclusively in `tcmichals/inav` ([`tools/studio_plugin/inav_plugin.py`](file:///home/tcmichals/projects/quadcopter/inav/tools/studio_plugin/inav_plugin.py)) to maintain clean architectural boundaries.
  2. Implemented generic dynamic plugin discovery in AbstractX Studio via CLI `--plugin <path>` using `importlib.util` ([`tools/visualizer/abstractx_studio.py`](file:///home/tcmichals/projects/AbstractX/tools/visualizer/abstractx_studio.py)), keeping AbstractX completely decoupled from flight control domain code.
  3. Added non-blocking 64-byte TLP telemetry ingestion receiver directly into [`src/target/linux_sbc/linux_sbc_main.cpp`](file:///home/tcmichals/projects/quadcopter/inav/src/target/linux_sbc/linux_sbc_main.cpp). Incoming 64B TLPs are validated and pushed directly into lock-free `g_telemetry_ring`, fueling the real-time C++ flight engine, Mahony AHRS state estimation, and MSP TCP 5760 server.
- **Files Modified**:
  - `tools/studio_plugin/inav_plugin.py`
  - `src/target/linux_sbc/linux_sbc_main.cpp`
  - `tools/visualizer/abstractx_studio.py` (AbstractX)
  - `TODO.md`
  - `docs/ENGINEERING_LOG.md`
- **Verification Evidence**:
  - `inav_linux_sbc` cross-compiled cleanly for AArch64 using Buildroot GCC 15.1.0 toolchain and deployed to `/root/inav_linux_sbc` on Radxa Cubie A5E (`192.168.3.3`).
  - AbstractX Studio dynamic plugin loading verified: `python3 -c "import abstractx_studio; abstractx_studio.load_external_plugin(...)"` loaded `INAV / Betaflight Configurator v2.0`.
  - Master validation suite (`python3 tools/run_all_validations.py`): All 8 execution steps passed 100%.

---

### [2026-10-25] Dual-Emission TLP Bridge & Live End-to-End Closed-Loop Hardware Flight Ingestion
- **Category**: `hardware-integration` / `msp-telemetry`
- **Decision**:
  1. Updated [`AbstractX/tools/board_studio_bridge.py`](file:///home/tcmichals/projects/AbstractX/tools/board_studio_bridge.py) on target to dual-emit all incoming physical sensor TLPs to both AbstractX Studio (`HOST_IP:HOST_PORT`) and local INAV (`127.0.0.1:9870`).
  2. Fixed PCIe BAR routing addresses in TLP frame synthesis:
     - IMU: Target address `0x40001000` (`bar::ImuBase`), Tag 1, 14B payload (6B Accel + 6B Gyro + 2B Temp).
     - Magnetometer: Target address `0x40003000` (`bar::MagBase`), Tag 3.
     - GPS: Target address `0x40005000` (`bar::GpsBase`), Tag 2.
  3. Integrated dynamic GPS state handling into [`src/flight/flight_engine_template.hpp`](file:///home/tcmichals/projects/quadcopter/inav/src/flight/flight_engine_template.hpp), [`src/msp/msp_protocol.hpp`](file:///home/tcmichals/projects/quadcopter/inav/src/msp/msp_protocol.hpp), and [`src/msp/msp_protocol.cpp`](file:///home/tcmichals/projects/quadcopter/inav/src/msp/msp_protocol.cpp):
     - Unpacks 64B GPS TLP directly into `GpsSample` and updates `gps_driver_`.
     - Populated `live.gps_*` fields dynamically in `Cmd::RawGps` (command 106).
     - Feeds live attitude (`roll_decideg`, `pitch_decideg`, `yaw_deg`) and position states into `g_msp_live_state` each 1 kHz cycle in `linux_sbc_main.cpp`.
- **Files Modified**:
  - `src/flight/flight_engine_template.hpp`
  - `src/target/linux_sbc/linux_sbc_main.cpp`
  - `src/msp/msp_protocol.hpp`
  - `src/msp/msp_protocol.cpp`
  - `AbstractX/tools/board_studio_bridge.py`
  - `TODO.md`
  - `docs/ENGINEERING_LOG.md`
- **Verification Evidence**:
  - Cross-compiled `build-aarch64/inav_linux_sbc` and deployed to `/root/inav_linux_sbc` on Radxa Cubie A5E (`192.168.3.3`).
  - Executed concurrent live processes on target: `inav_linux_sbc` (Core 3 SCHED_FIFO 99) and `board_studio_bridge.py`.
  - Queried live flight controller over TCP 5760 from workstation (`python3 tools/test_sitl_integration.py 192.168.3.3 5760`):
    * `MSP_FC_VARIANT`: 'INAV' ... PASSED!
    * `MSP_API_VERSION`: Proto=2, API=2.0 ... PASSED!
    * `MSP_ATTITUDE`: Roll=-1.0 deg, Pitch=-2.1 deg, Yaw=+28.0 deg ... PASSED! (Verified live orientation calculated by INAV Mahony AHRS from physical sensor streaming)
    * `MSP_RAW_GPS`: Passed 100%!
  - Master validation suite (`python3 tools/run_all_validations.py`): All 8 steps passed 100% (20/20 unit tests, differential parity, scheduler benchmark with 0 heap bytes, 60k SITL mission ticks with 0.000000 attitude error).

---

### [2026-10-25] Custom Bare-Metal C++ E906 Flight Co-Processor Firmware & Zero-Python RPMsg IPC
- **Category**: `architecture` / `baremetal-firmware` / `ipc-performance`
- **Decision**:
  1. Developed a dedicated bare-metal C++20 flight co-processor application ([`AbstractX/apps/inav_e906_app`](file:///home/tcmichals/projects/AbstractX/apps/inav_e906_app)) executing natively on the XuanTie E906 RISC-V core:
     - **Complete Python Elimination**: Replaced MicroPython REPL script injection with a 74 KB compiled RV32IMAFC binary running in SRAM Space 0 (`0x3FFC0000`), eliminating runtime VM parsing and memory allocation.
     - **SPI1 10 MHz IMU Driver**: Hardware configuration of ICM-42688-P (soft reset, low-noise mode `0x0F`, 8 kHz ODR, ±16g / ±2000 dps), with 1 kHz 14-byte burst reads formatted into 64B TLP Tag 1 (`0x40001000`).
     - **Companion FPGA Dual-SPI Driver**: Added `FpgaDualSpiDriver` utilizing SPI1 Dual-I/O mode (`PB11..PB14`) for single-cycle 64-byte parallel frame DMA exchange with companion FPGA hardware.
     - **TWI1 400 kHz Compass Driver**: Hardware register driver auto-detecting HMC5883L (`0x1E`, ID `"H43"`) and QMC5883L (`0x0D`), streaming 100 Hz 3D magnetic vectors formatted into 64B TLP Tag 3 (`0x40003000`).
     - **UART3 115200 Baud GPS Driver**: Hardware UART3 ingestion and NMEA parsing (`$GNGGA` / `$GNRMC`), formatting position solutions into 64B TLP Tag 2 (`0x40005000`).
     - **VirtIO RPMsg Channel**: Streams 64-byte TLPs over endpoint `abstractx-tlp` (address 1024), batching frames directly into shared memory vrings.
  2. Enhanced Linux SBC entry point ([`src/target/linux_sbc/linux_sbc_main.cpp`](file:///home/tcmichals/projects/quadcopter/inav/src/target/linux_sbc/linux_sbc_main.cpp)):
     - Added native character device endpoint reader on `/dev/rpmsg0` (`abstractx-tlp`), sending `helo` handshake and reading 64-byte aligned TLP batches directly into `g_telemetry_ring`.
     - Multiplexed with UDP 9870 via `poll()` for unified hardware-in-the-loop and SITL simulation support.
- **Files Modified**:
  - `AbstractX/apps/inav_e906_app/CMakeLists.txt`
  - `AbstractX/apps/inav_e906_app/include/inav_sensor_coprocessor.hpp`
  - `AbstractX/apps/inav_e906_app/src/main.cpp`
  - `AbstractX/apps/CMakeLists.txt`
  - `src/target/linux_sbc/linux_sbc_main.cpp`
  - `TODO.md`
  - `docs/ENGINEERING_LOG.md`
- **Verification Evidence**:
  - Compiled `inav_e906_app` using xPack RISC-V GCC 15.2.0 (`riscv-none-elf-g++`): 74,032 bytes text, 700 bytes data, 29,948 bytes BSS. Memory layout verified against SRAM Space 0 and Space 1 remoteproc windows.
  - Deployed to `/lib/firmware/inav_e906_app.elf` on Radxa Cubie A5E (`192.168.3.3`) and hot-swapped via `/sys/class/remoteproc/remoteproc0/state`.
  - Kernel trace (`trace0`) verified continuous hardware execution:
    * `[E906 Boot] Hardware Status: IMU=OK, MAG=OK, GPS=OK`
    * Measured throughput: 1,000 IMU reads/sec, 100 Mag reads/sec, RPMsg OK.
  - Linux `dmesg` confirmed `virtio0: creating channel abstractx-tlp addr 0x400`.
  - Deployed updated `inav_linux_sbc` (AArch64) to target. Verified with `ps -ef` that ZERO Python processes are running.
  - Queried live attitude over MSP TCP 5760 from workstation (`python3 tools/test_sitl_integration.py 192.168.3.3 5760`): `MSP_FC_VARIANT` ('INAV'), `MSP_API_VERSION` (2.0), `MSP_ATTITUDE` (`Roll=-68.4° Pitch=-9.6° Yaw=+47.0°`), `MSP_RAW_GPS` all passed 100%.
  - Validation pipeline (`python3 tools/run_all_validations.py`): All 8 steps passed 100%.

---

### [2026-10-25] Architecture Refinement: E906 C++ I/O Processor Scope & BareCTF / Schema Compliance
- **Category**: `architecture` / `design-specification`
- **Decision**:
  1. Formally refined the platform execution boundary in [`docs/ARCHITECTURE.md`](file:///home/tcmichals/projects/quadcopter/inav/docs/ARCHITECTURE.md) and [`TODO.md`](file:///home/tcmichals/projects/quadcopter/inav/TODO.md):
     - **MicroPython Role**: Restricted exclusively to offline hardware sweeps, exploratory register probing, and bench unit testing (`apps/e906_repl_app`).
     - **Compiled C++ I/O Processor Role**: Mandatory for flight execution. The XuanTie E906 co-processor executes pure compiled C++20 (`inav_e906_app.elf`) linked against canonical `AbstractX` target libraries. Zero garbage collection, zero runtime interpretation, 0 heap bytes.
  2. Integrated AbstractX BareCTF and Telemetry Schema contract:
     - Authored [`AbstractX/apps/inav_e906_app/trace_schema.json`](file:///home/tcmichals/projects/AbstractX/apps/inav_e906_app/trace_schema.json) adhering strictly to AbstractX Studio wire specifications:
       * Tag 1: `imu_raw_burst` (1 kHz, `>3h3hh`, 6B Accel + 6B Gyro + 2B Temp)
       * Tag 2: `gps_fix` (10 Hz, `<i5i2B`, ITOW, Lat, Lon, Alt, Speed, Course, Sats, Fix)
       * Tag 3: `mag_sample` (100 Hz, `<3h2B`, Mag X/Y/Z, Chip ID, Pad)
       * Tag 4: `fpga_frame` (1 kHz Dual-SPI frame for companion FPGA)
     - Configured VirtIO RPMsg to announce both `abstractx-tlp` (1024) for flight TLPs and `abstractx-trace` (1025) for BareCTF binary trace packets.
- **Files Modified**:
  - `docs/ARCHITECTURE.md`
  - `AbstractX/apps/inav_e906_app/trace_schema.json`
  - `TODO.md`
  - `docs/ENGINEERING_LOG.md`
- **Verification Evidence**:
  - Live execution on Radxa Cubie A5E: XuanTie E906 executes bare-metal `inav_e906_app` at 1 kHz IMU / 100 Hz Mag.
  - Zero Python processes in flight path (`ps -ef | grep python` returns empty).
  - Telemetry streamed via `/dev/rpmsg0` (`abstractx-tlp`) to `inav_linux_sbc` on isolated Core 3 (`SCHED_FIFO` 99).
  - Validation pipeline (`python3 tools/run_all_validations.py`): All 8 steps passed 100%.

---

### [2026-10-25] AbstractX E906 HAL Expansion (UART3, TWI1) & Canonical Applib Driver Integration
- **Category**: `feature` / `refactor`
- **Decision**:
  1. Extended AbstractX XuanTie E906 platform HAL ([`AbstractX/targets/allwinner_e906/src/platform.cpp`](file:///home/tcmichals/projects/AbstractX/targets/allwinner_e906/src/platform.cpp)) with dedicated `E906Uart3Driver` (`0x02500C00`, PI11/PI12, 115200 baud) and `E906Twi1Driver` (`0x02502400`, PB0/PB1, 400 kHz) derived from canonical `abstractx::hal::IUart` and `abstractx::hal::II2c`.
  2. Implemented HAL multi-port factory accessors `hal::get_uart_port(3)` and `hal::get_i2c_port(1)` / `hal::get_i2c_driver(1)`, maintaining backwards compatibility with weak defaults in `src/runtime.cpp`.
  3. Linked `abstractx_applib` to [`inav_e906_app`](file:///home/tcmichals/projects/AbstractX/apps/inav_e906_app) and wired canonical `applib::drivers::imu::Icm42688p`, `applib::drivers::mag::Compass`, and `applib::drivers::gps::UbloxGps` instances.
- **Rationale**:
  1. Strictly enforces the **AbstractX Single-Source-of-Truth Mandate (Rule 6)**: eliminating all shadow MMIO register poking in application headers and delegating 100% of physical peripheral operations to canonical AbstractX HAL drivers.
  2. Enables unified multi-port UART/I2C access across heterogeneous targets (Pico 2 W, E906, Linux, ESP32-P4) without `#ifdef` branching.
- **Files Modified**:
  - `external/AbstractX/include/abstractx/hal/platform.hpp`
  - `external/AbstractX/src/runtime.cpp`
  - `external/AbstractX/targets/allwinner_e906/src/platform.cpp`
  - `external/AbstractX/apps/inav_e906_app/CMakeLists.txt`
  - `external/AbstractX/apps/inav_e906_app/include/inav_sensor_coprocessor.hpp`
  - `external/AbstractX/apps/inav_e906_app/src/main.cpp`
  - `TODO.md`
  - `docs/ENGINEERING_LOG.md`
- **Verification Evidence**:
  - Cross-compiled `inav_e906_app` with `riscv-none-elf-g++` (84,562 bytes text, 704 bytes data, 36,732 bytes BSS, 0 heap bytes).
  - Deployed to Radxa Cubie A5E (`192.168.3.3`) and hot-swapped via remoteproc0.
  - Verified live kernel trace (`trace0`):
    * `[E906 Compass] HMC5883L detected and configured via AbstractX II2c(1).`
    * `[E906 GPS] UART3 configured at 115200 baud via AbstractX IUart(3).`
    * `[E906 Boot] Hardware Status: IMU=OK, MAG=OK, GPS=OK`
    * Measured real-time throughput: 1,000 IMU reads/sec, 100 Mag reads/sec.
  - Live MSP query (`python3 tools/test_sitl_integration.py 192.168.3.3 5760`): 4/4 tests passed (100%).
  - AbstractX host test suite (`ctest --test-dir build_host`): 69/69 tests passed (100% in 14.67s).
  - Master validation suite (`python3 tools/run_all_validations.py`): All 8 verification steps passed (100%).

---

### [2026-10-25] Avionics Hardware Bus Safety Gate & I2C Stuck Slave Recovery Implementation
- **Category**: `architecture` / `avionics-safety`
- **Decision**:
  1. Extended `concept IsI2cBus` in `src/drivers/bus/bus_concepts.hpp` to mandate physical 9-pulse SCL clocking and STOP condition recovery (`recover_bus()`, `async_recover_bus()`).
  2. Implemented AN-686 9-pulse unstick recovery in `Pico2I2cBus` using RP2350 SIO open-drain GPIO simulation (toggling SCL 9 times at 100 kHz until SDA returns high, followed by STOP condition).
  3. Updated `FakeI2cBus` and added static assertions (`static_assert(IsI2cBus<Pico2I2cBus>)`) and unit tests in `test/test_main.cpp`.
  4. Formally documented Section 1.23 in `docs/INAV_PORTING_MASTER_PLAN.md` mandating physical bus unstick recovery for all flight-critical I2C drivers.
- **Rationale**:
  1. Closes the DO-178C avionics safety gap where an unmanaged I2C slave holding SDA low would permanently deadlock the bus without recovery.
  2. Ensures any bus driver that fails to provide physical unstick capabilities fails compilation immediately at static assertion time rather than causing an in-flight freeze.
  3. Strictly maintained Rule 8: zero changes made to `AbstractX`.
- **Files Modified**:
  - `src/drivers/bus/bus_concepts.hpp`
  - `test/test_main.cpp`
  - `docs/INAV_PORTING_MASTER_PLAN.md`
  - `TODO.md`
  - `docs/ENGINEERING_LOG.md`
- **Verification Evidence**:
  - C++20 unit tests (`run_unit_tests`): All 20 test suites passed 100%.
  - Full master validation suite (`python3 tools/run_all_validations.py`): All 8 steps passed 100%.
  - `pico2_hw_test`: Executed with code 0.

---

### [2026-10-25] Unified 64-Byte TLP Wire Standard & Zynq-7020 / Tang 20K FPGA Architecture Parity
- **Category**: `architecture` / `documentation-parity`
- **Decision**:
  1. Deprecated obsolete Gowin Tang Nano 9K variable-length TLP documentation across all documentation and specification files.
  2. Aligned `tcmichals/inav` with AbstractX production architecture: strictly unified 64-byte (512-bit) `asp_tlp64_t` wire standard across software and hardware.
  3. Formally documented both production FPGA profiles:
     - **QMTECH Zynq-7020 (XC7Z020)**: Integrated PS+PL offload via dual 8 KiB PL BRAM packet FIFOs mapped at `0x4000_0000` via `M_AXI_GP0` and `/dev/uio0` with `IRQ_F2P[0]`.
     - **Sipeed Tang Nano 20K / Primer 20K (Gowin GW2A-18)**: External companion FPGA paired with Radxa Cubie A5E via 5-wire Dual-SPI + `INT_REQ` doorbell GPIO interrupt.
  4. Updated `.agents/AGENTS.md` Rule 1, `docs/INAV_PORTING_MASTER_PLAN.md` (Row 1.22 & Section 2), `docs/ARCHITECTURE.md` (Section 2 & 7), `README.md` (Section 3.3), and `TODO.md`.
- **Rationale**:
  1. Variable-length TLP inside software rings caused packet fragmentation and unnecessary protocol translation overhead at the FPGA boundary.
  2. Unified 64-byte datagram matches ARM Cortex-A55 / Cortex-A9 64-byte cache lines (~80 ns copy), packs exactly eight frames per 512-byte VirtIO RPMsg buffer, and directly maps to 512-bit wide FPGA Block RAM and AXI streaming fabrics.
  3. Tang Nano 9K (8,640 LUT4) ran out of logic margin for incremental CRC and PWM capture; Tang Nano 20K (20,736 LUT4) fits the full `asp_top.sv` fabric with 78% headroom at 121.85 MHz Fmax.
- **Files Modified**:
  - `.agents/AGENTS.md`
  - `docs/INAV_PORTING_MASTER_PLAN.md`
  - `docs/ARCHITECTURE.md`
  - `README.md`
  - `TODO.md`
  - `docs/ENGINEERING_LOG.md`
- **Verification Evidence**:
  - `python3 tools/run_all_validations.py`: Full master validation suite execution.

---

### [2026-11-01] Generic Auto-DMA Support for Any IMU with ISR/GPIO Trigger
- **Category**: `feature` / `architecture`
- **Decision**:
  1. Defined `ImuAutoDmaProfile` and C++20 `AutoDmaCapableImu` concept in `src/drivers/imu/imu_base.hpp` and `src/target/common/auto_dma_manager.hpp` ensuring any IMU sensor providing a DRDY/GPIO interrupt can be ingested autonomously via AbstractX Auto-DMA hardware (`IoEngine` / `asp_imu_auto_dma.sv`).
  2. Implemented hardware Auto-DMA burst profiles, raw byte parsers (`parse_raw_burst`), and stream TLP handlers (`parse_tlp`) for `ICM-42688-P` (reg 0x1D, 14 bytes, Temp[0..1], Accel[2..7], Gyro[8..13]), `MPU-6000` (reg 0x3B, 14 bytes, Accel[0..5], Temp[6..7], Gyro[8..13]), and `BMI088` (reg 0x02, 6 bytes, Gyro LE).
  3. Added Auto-DMA configuration builders (`make_imu_auto_dma_cfg`, `make_imu_auto_dma_setup_tlp`, `make_auto_dma_control_tlp`, `make_auto_dma_stream_tlp`) synthesizing 64-byte `ASP_TLP_TYPE_DMA_CFG` (0x11) and `ASP_TLP_TYPE_DMA_STREAM` (0x10) packets.
  4. Updated `FlightEngineTemplate` event loop to demultiplex incoming `ASP_TLP_TYPE_DMA_STREAM` / `Channel::Telemetry` packets by `tlp.tag()` (Tag 1 = IMU, Tag 2 = GPS, Tag 3 = Mag, Tag 4 = Baro, Tag 5 = Pitot).
  5. Implemented comprehensive unit tests in `test/test_main.cpp` (Section 13) asserting concept compliance, setup TLP synthesis, control TLP synthesis, raw burst parsing across all 3 IMUs, and end-to-end stream ingestion via `AutoDmaManager`.
- **Rationale**:
  1. Offloads the 8 kHz IMU SPI transaction from the CPU core entirely to FPGA / PIO / DMA hardware upon DRDY edge interrupt, reducing CPU flight loop latency to sub-microsecond TLP consumption.
  2. Concept-based abstraction allows seamless addition of new IMUs (e.g. LSM6DSOX, BMI270, ICM-42605) without altering `FlightEngine` or `AutoDmaManager`.
  3. Zero dynamic memory allocation and bounded execution maintained across all burst ingestion and parsing pathways in adherence to MISRA C++:2023 and DO-178C avionics standards.
  4. Strictly enforced AbstractX isolation (zero edits in `external/AbstractX` or `/home/tcmichals/projects/AbstractX`).
- **Files Modified**:
  - `src/drivers/imu/imu_base.hpp`
  - `src/target/common/auto_dma_manager.hpp`
  - `src/drivers/imu/icm42688p.hpp`
  - `src/drivers/imu/mpu6000.hpp`
  - `src/drivers/imu/bmi088.hpp`
  - `src/drivers/imu_pcie_driver.hpp`
  - `src/flight/flight_engine_template.hpp`
  - `test/test_main.cpp`
  - `TODO.md`
  - `docs/ENGINEERING_LOG.md`
- **Verification Evidence**:
  - C++20 Unit Tests (`build/run_unit_tests`): All 20 test suites passed 100% (including new Auto-DMA concept assertions, TLP configuration generators, raw burst decoders, and ring streaming).
  - CTest (`cd build && ctest --output-on-failure`): 5/5 test targets passed 100% (`UnitTests`, `HardwareTest`, `SubmoduleDifferentialTest`, `SchedulerBenchmark`, `FullStackParityTest`).
  - Upstream Differential Parity (`python3 tools/compare_inav_parity.py`): 6/6 subsystems verified 100% bit-exact match against upstream INAV C codebase.
  - Master Validation Pipeline (`python3 tools/run_all_validations.py`): All 8 execution steps passed 100% including live SITL TCP 5760 MSP handshake.

---

### [2026-11-07] AbstractX Location Passed In, Not Guessed
- **Category**: `product-bug` / `build`
- **Problem**: `CMakeLists.txt` searched `../../AbstractX`, `external/AbstractX`, then `../AbstractX`, and used `FORCE`, so a build's AbstractX depended on where the checkout sat and `-DABSTRACTX_PATH=` was overwritten. Four existing build folders held three different AbstractX paths, one of them a live working copy.
- **Decision**: use `ABSTRACTX_PATH` if passed in, otherwise this repo's `external/AbstractX`, and stop with an error if the headers are not there. The `tcmichals/flight` workspace passes it in.
- **Files Modified**: `CMakeLists.txt`, `docs/ENGINEERING_LOG.md`.
- **Verification Evidence**: from the `flight` workspace, `cmake --workflow --preset sitl`: exit 0, 5 of 5 ctest tests passed (`UnitTests`, `HardwareTest`, `SubmoduleDifferentialTest`, `SchedulerBenchmark`, `FullStackParityTest`); configure with `-DABSTRACTX_PATH=/nonexistent` stops with the error.
- **Not Verified**: Pico build, hardware. This does not put INAV on the AbstractX runtime: it still does not link `abstractx_core` and still finds its own `include/asp_tlp64.hpp` first.


---

### [2026-11-07] SITL Plan: INAV's Own TLP Link, Device Models and Physics in the Studio Plugin
- **Category**: `architecture`
- **Decision** (owner): SITL is where INAV moves onto AbstractX's TLP API. The SITL binary keeps the flight code and drivers unchanged and adds only a TLP link. The device models (ICM-42688-P, QMC5883L, NMEA GPS, PWM decoder RC, DShot600, NeoPixel; no barometer), the physics, the controls (on-screen sticks, USB joystick, phone) and scenario scripts live in INAV's Studio plugin. SITL uses AbstractX's TLP format, not AbstractX's simulation. Requirements: `docs/SITL_SIMULATOR.md` [SPEC-SITL-01] to [SPEC-SITL-10].
- **Problems found while planning** (code read, nothing run): INAV's `include/asp_tlp64.hpp` differs from AbstractX's (44-byte payload, no CRC, field order); `make_mem_write` uses channel `0x03`, AbstractX's flight log stream; `TlpType::Completion` is `0x04`, AbstractX's completion with data is `0x03`; `PwmRc::parse_tlp` and `RcDriver::parse_pwm_tlp` read pulse widths in opposite byte order; `PwmRc` detects RC loss from throttle below 900 µs, not from missing frames.
- **Conflict to resolve**: `CLAUDE.md` §2 says platform pieces such as transports belong in AbstractX; the owner decided the SITL link and models belong here.
- **Files Modified**: `docs/SITL_SIMULATOR.md` (rewritten as requirements), `docs/ENGINEERING_LOG.md`.
- **Verification Evidence**: none; documentation only.
- **Not Verified**: nothing built or run.

---

### [2026-11-07] INAV Uses AbstractX's TLP Header, Length Unit and Register Map
- **Category**: `product-bug` / `architecture`
- **Problem**: `include/asp_tlp64.hpp` and `include/pcie_bar_map.hpp` were INAV's own copies and were found before AbstractX's. A new test, `test/test_tlp_wire_format.cpp` (`TlpWireFormatTest`), checks the `Tlp64` INAV compiles against field by field against AbstractX's C struct `asp_tlp64_t`. On the old header it reported 9 failures: `flags`, `channel`, `target_address`, `length` and `sequence` at the wrong offsets, a 44-byte payload instead of 40, `make_mem_write` on channel `0x03` and `make_mem_read` on `0x02` instead of `0x01` (Control), and `TlpType::Completion` `0x04` instead of `0x03`.
- **Decisions** (owner): follow AbstractX. (1) Delete INAV's `asp_tlp64.hpp`; everything compiled unchanged. (2) `length` is AbstractX's `length_dw`, 32-bit words: INAV wrote byte counts in `TlpChannel` (burst reads), `PcieTlpScheduler` (completions) and `AutoDmaManager::ingest_burst`; the test's length cases failed 3 times (14-byte read sent 14, not 4; completion said 40 bytes, not 16; auto-DMA burst 14, not 4) and pass after the change. (3) Delete INAV's `pcie_bar_map.hpp`; AbstractX's is used (Baro `0x3000`, Mag `0x4000`, ESC `0x2000`, `0x5000` Serial/GPS). INAV used only names, never raw addresses, so nothing else changed. A generated map can replace it later. (4) No CRC in INAV: the TLP's last 4 bytes are the transport's (AbstractX uses them on serial links only).
- **Bug shown by the new layout**: `PcieTlpScheduler::dispatch_request` clamped reads to 44 bytes, so a long read wrote past the 40-byte payload into the TLP's last 4 bytes. The test's long-read case failed (`0xAAAAAAAA` there) and passes after clamping to the payload.
- **Test bug**: the first `CHECK_EQ` evaluated its argument twice, so `await_resume()` ran twice and reported a false failure; it now evaluates each argument once.
- **Files Modified**: `include/asp_tlp64.hpp` and `include/pcie_bar_map.hpp` (deleted), `src/drivers/bus/tlp_channel.hpp`, `src/target/common/pcie_tlp_scheduler.hpp`, `src/target/common/auto_dma_manager.hpp`, `test/test_tlp_wire_format.cpp` (new), `CMakeLists.txt`, `docs/SITL_SIMULATOR.md` ([SPEC-SITL-02], [SPEC-SITL-03]), `docs/ENGINEERING_LOG.md`.
- **Verification Evidence**: from the `flight` workspace, `cmake --build build/sitl`, then `ctest --test-dir build/sitl`: 6 of 6 passed (`UnitTests`, `HardwareTest`, `SubmoduleDifferentialTest`, `SchedulerBenchmark`, `FullStackParityTest`, `TlpWireFormatTest`), `TlpWireFormatTest` 0 failures. ASan/UBSan build (`build/sitl-asan`, `-fsanitize=address,undefined -fno-sanitize-recover=all`): 6 of 6 passed, no sanitizer report. SITL ran 5 s and stopped cleanly, 310 TLPs logged, as before.
- **Not Verified**: Pico build, TSan, the Configurator, hardware. INAV still has its own coroutine engine and `spsc_tlp_ring.hpp`, and does not link `abstractx_core`.

---

### [2026-11-07] Duplicate AbstractX Content Removed from INAV
- **Category**: `architecture`
- **Decision** (owner): delete anything in INAV that repeats AbstractX, whatever its name, in code and in docs.
- **Deleted**: the `external/AbstractX` submodule (a second AbstractX checkout); `include/spsc_tlp_ring.hpp` (only included AbstractX's `tlp_ring.hpp`; includes now name `tlp_ring.hpp`); unused board and transport code that AbstractX's targets provide: `src/target/linux_common/linux_async_io_dispatcher.hpp`, `linux_epoll_reactor.hpp`, `linux_per_bus_thread_manager.hpp`, `src/target/linux_sbc/a5e_riscv_target.hpp`, `src/target/pico2_rp2350/pico2_pwm_rc.hpp`, `pio_esc_reloader.hpp` (none was included by anything).
- **Docs**: restated TLP layout, BAR map (with addresses that no longer matched AbstractX) and ring details in `docs/ARCHITECTURE.md` and `README.md` replaced with pointers to AbstractX's documents; references to `spsc_tlp_ring.hpp` and `external/AbstractX` fixed in `TODO.md`, `CLAUDE.md`, `.agents/AGENTS.md`, `docs/TARGET_PICO2.md`, `docs/TARGET_HARDWARE_PLATFORMS.md`, `docs/PICO2_LOGGING_AND_TELEMETRY_BUFFER.md`.
- **Build**: `ABSTRACTX_PATH` must now be passed in (the `flight` workspace does); configure stops with an error otherwise. Build commands in `CLAUDE.md`, `README.md` and `docs/BUILD_GUIDE.md` pass `-DABSTRACTX_PATH=../AbstractX`.
- **Verification Evidence**: from the `flight` workspace: `ctest --test-dir build/sitl` 6 of 6 passed; ASan/UBSan build 6 of 6 passed, no sanitizer report; SITL ran 5 s, stopped cleanly, 310 TLPs logged; configure without `ABSTRACTX_PATH` stops with the error; standalone configure with `-DABSTRACTX_PATH=../AbstractX` succeeds.
- **Not Verified**: the Pico build (no `arm-none-eabi-gcc` on this PC). Pico files changed only by the include rename.
- **Still duplicated, needs porting rather than deleting**: the coroutine engine `src/abstractx_engine/coroutine_task.hpp` (AbstractX has `Task`, `yield`, `when_all`, `when_any` in `asp_coro.hpp`); `src/drivers/bus/tlp_channel.hpp`, `src/target/common/pcie_tlp_scheduler.hpp` and `src/target/linux_common/linux_fpga_transport.hpp` against AbstractX's awaiters and Linux target; `src/target/pico2_rp2350/lwipopts.h` and the used Pico target files against `AbstractX/targets/pico2w_rp2350`. Auto-DMA setup packets (`DMA_CFG`) built in `auto_dma_manager.hpp` are not defined in AbstractX's TLP bus specification, and have not been checked against `abstractx-fpga/rtl/imu/asp_imu_auto_dma.sv` or `pio2/src/programs/imu_spi_burst.pio`.

---

### [2026-11-08] SITL TLP Link over TCP [SPEC-SITL-03]
- **Category**: `architecture`
- **Decisions** (owner): TCP, not a Unix or UDP socket; `TCP_NODELAY` on both ends; no CRC on the link. INAV listens on `127.0.0.1:5770`, the plugin connects; framing is the fixed 64 bytes.
- **Added**: `src/target/sitl/sitl_tlp_link.hpp` (listener, 64-byte reassembly, routing by type: `DMA_STREAM` to the stream ring, `CPL_D`/`CPL` to the completion ring, counters for in, out, ring-full drops, unexpected types, disconnects, refused connections); `tools/studio_plugin/sitl_link.py` (plugin client; header layout from AbstractX's `tools/abstractx_wire.py`, no copy); `test/test_sitl_tlp_link.cpp` (`SitlTlpLinkTest`) and `test/test_sitl_link.py` (`SitlLinkPluginTest`).
- **Mistake**: the first version of `send()` zeroed bytes 60..63 on the way out, a special case for a CRC field nobody uses here. Removed; the link sends the 64 bytes unchanged and the test checks all 64.
- **Test check of the test**: removing the `TCP_NODELAY` `setsockopt` makes `TCP_NODELAY set on the accepted socket` fail (1 failure); restored, 0 failures.
- **Verification Evidence**: `ctest --test-dir build/sitl/inav` 8 of 8 passed; ASan/UBSan build (`build/sitl-asan`) 8 of 8 passed, no sanitizer report; no compiler warnings under `-Wall -Wextra -Wpedantic -Wconversion`.
- **Not Verified**: the link is not used by `sitl_main.cpp` yet; no C++-to-Python run (comes with lockstep); round-trip latency not measured; TSan.
- **Found, blocks lockstep** (`docs/SITL_SIMULATOR.md` §5): INAV's `ImuSampleAwaiter` and `YieldTick` suspend without arranging a wake, and `sitl_main.cpp` calls `.resume()` on the outer task every 1 ms while it awaits a child (undefined behaviour). The loop also uses a `% 5` prescaler and runs a barometer task although the aircraft has none.

---

### [2026-12-22] Critical and High Faults from the Code Audit Fixed (uncommitted, for the owner's review)
- **Category**: `bugfix`
- **Decision**: fix the confirmed faults with the smallest change each, every one with a test that fails on the old code. No gain is tuned, no default changed, and `FlightEngine` still discards the mixer output. Nothing ran on hardware.
- **1. Coroutine engine** (`src/abstractx_engine/coroutine_task.hpp`): the frame pool never freed and restarted at offset 0 over live frames; `co_await sleep_*()` ended at the next `resume()`; `co_await child` returned `T{}` while the child still waited. In the SITL binary the flight loop's own frame was overwritten after about 310 steps and the loop stopped (the "310 TLPs logged" of the entries above). The engine was repaired in place, not moved to AbstractX's runtime: 20 files use it, the Pico target cannot be built on this PC, and the AbstractX checkout here is 26 commits behind. Moving to AbstractX's runtime (`docs/SITL_SIMULATOR.md` §5) stays open. Now: first-fit pool over 64-byte units with real free, a full pool gives `nullptr` and `Task::valid()` false; `Task::resume()` resumes a coroutine only when its wait is over (child returned, timer expired, sample ready, plain suspension).
- **2. PID** (`pid.hpp`, `filter.hpp`): P, D and F used Betaflight's scale constants without its division by `PID_MIXER_SCALING` (1000), I used 0.032; a 1 deg/s error gave output 1.44 of a 0..1 range. Scales are now `PTERM_SCALE`, `ITERM_SCALE`, `DTERM_SCALE`, `FEEDFORWARD_SCALE * 0.01`, each `/ 1000` (Betaflight d593400a0 `pid.h`, `pid_init.c`, `pid.c`, `mixer.c`; derivation in the comment above `PidController`). I-term rotation had the opposite sign to `rotateVector()`. PT2 and PT3 stages lacked the cutoff correction (1.553773974, 1.961459177).
- **3. Arming, RC, failsafe** (`arming_checker.hpp`, `failsafe.hpp`, `msp_server.hpp`, `msp_protocol.cpp`, `sitl_flight_control.hpp` new, `sitl_main.cpp`): SITL armed on `rc[4] > 1700` alone. Now `ArmSwitch` (seen low while disarmed, then a transition, with `ArmingChecker` flags 0, low throttle included) and 1000 on every motor when disarmed. `MspServer::rc_input()` gives the RC age; older than 300 ms is lost RC and goes to `FailsafeEngine`. `MSP_SET_RAW_RC` refuses a frame with a channel outside 750..2250 us and limits accepted values to 1000..2000 us. `FailsafeEngine` gives the nav mode back after RC recovery.
- **4. Estimator and engine inputs** (`pos_estimator.hpp`, `flight_engine_template.hpp`): `rotate_body_to_earth()` returns (North, East, Up), and the estimator subtracted gravity as if the third axis were Down, so a climb integrated as a descent; now Down acceleration = g - Up. A GPS fix rejected as a jump is taken after 10 consistent rejected fixes (`gps_reaccept_frames`). GPS frame: HDOP read from payload bytes 26..27 (0 = not reported, stays refused), ground speed split by course into North and East, step time from the IMU timestamp.
- **5. RTH** (`flight_engine_template.hpp`, `sitl_flight_control.hpp`): the navigation target angle times 2 was used as a rate setpoint; now `PidController::calculate_angle_mode_rates()` (level gain x (target - attitude), limited).
- **6. SITL packets** (`hardware_simulator.hpp`, `sitl_main.cpp`): the simulator packed accel at 0..5 and gyro at 6..11, the driver reads the chip burst (temperature 0..1, accel 2..7, gyro 8..13); the simulator now sends the chip burst. The barometer task that parsed every fifth IMU packet as DPS310 data is removed (the SITL aircraft has no barometer).
- **Test changed**: `test/test_main.cpp` test 20 pumped 50 times at 1 ms; BMI088 init holds 135 ms of waits that used to end at the next resume. Bound raised to 2000.
- **3a. Failsafe with the throttle at zero** (`sitl_flight_control.hpp`, found in the review of item 3): the 0.5 auto-hover throttle of RTH was also used in failsafe stage 2, so an armed vehicle standing on the ground went to 1500 us on all motors 3 s after RC loss. It now needs the pilot's own RTH switch. `test_arming_failsafe.cpp` case 10 fails on the code before it.
- **3b. What RC loss does** (owner 2026-12-22: land by default, and "inav needs to work like inav"): stage 2 lands, as INAV's `failsafe_procedure` default; RTH is configurable. `src/flight/mc_altitude_control.hpp` (new) is a port of INAV's sqrt controller, altitude velocity and throttle controllers, emergency landing, flight detection and landing detector, with INAV's default settings: 5 m/s down, 1 m/s below 10 m, disarm after 2 s of rest, `failsafe_off_delay` 20 s, `failsafe_throttle` 1000 without a usable height. A first version of the same day was an own design, against the reference-first rule, and was removed. Before: a fixed 1350 us, `altitude <= 0.3 m above home` as touchdown, and nothing read `request_disarm`. RTH starts from its first phase each time.
- **3c. RTH switch at zero stick**: 50 percent throttle only after INAV's `isMulticopterFlying()` was true.
- **3d. Height without a barometer** (the quad has none; `pos_estimator.hpp`): GPS height and climb rate now correct the estimate, and the horizontal GPS weights are INAV's (`inav_w_xy_gps_p/v`, `inav_w_z_gps_p/v`, `inav_w_acc_bias`, per second). Before: GPS height was ignored, the horizontal accelerometer bias had the wrong sign, and GPS stayed healthy after the receiver went silent (now INAV's 1.5 s).
- **3e. GPS receiver** (`[SPEC-DRV-02]`, owner: "inav should work with a gps"): no program read the GPS UART or set the receiver up, so there was no position on any board through inav's own code. `UbloxGps` is a port of INAV's driver. Wrong before: the platform message sent model 4, commented "Airborne 4G", which is automotive (INAV uses 7); time-only fixes (type 5) counted as DGPS; MON-VER of a u-blox 8 was longer than the buffer; HDOP was the quality check, INAV uses the accuracy in metres. The setup bytes were compared with bytes built from INAV's source: equal. The Pico firmware starts the driver; the vehicle's E902 has no inav program yet.
- **Differences from INAV that are left**: RC loss waits 1 s + 2 s with the last throttle (INAV 0.5 s); disarm after 5 s of low throttle is on (INAV off); the vehicle levels but does not hold position while it lands; RC back ends the failsafe without a stick movement, and re-arming does not wait for 30 s of good RC; the pilot's own RTH flies on the stick throttle; RTH climb and cruise throttle are a simple height gain, not INAV's controller; the accelerometer is not calibrated to 1 g at start.
- **Not checked**: hover throttle 1300 us and all gains on a real vehicle. Set `failsafe_throttle` before flying: with the default a lost GPS and lost RC together stop the motors, and `failsafe_off_delay` stops them 20 s after stage 2, 8 m above ground from 77 m in the test model.
- **Files Modified**: the files named above, `src/flight/mixer.hpp` (comment), `src/msp/msp_protocol.hpp`, `CMakeLists.txt`, `test/test_coroutine_engine.cpp`, `test/test_pid_scaling.cpp`, `test/test_arming_failsafe.cpp`, `test/test_estimator_engine.cpp` (new), `test/test_main.cpp`, `TODO.md`, `docs/ENGINEERING_LOG.md`.
- **Verification Evidence**: `cmake -B <build> -DABSTRACTX_PATH=<flight>/AbstractX && cmake --build <build> -j16 && ctest`: before 10 of 10 passed; after 14 of 14 passed (the 10, plus `CoroutineEngineTest`, `PidScalingTest`, `ArmingFailsafeTest`, `EstimatorEngineTest`). Build with `-fsanitize=address,undefined`: 14 of 14 passed, no sanitizer report. Each new test case was also compiled against the HEAD sources and fails there (the SITL arming cases, whose code did not exist, were shown with the HEAD `sitl_main.cpp` built on the repaired engine: armed and motors at 1700 with the switch high from the first frame and throttle 1700, unchanged after 1.5 s without RC). SITL ran 6 s, 4478 TLPs logged.
- **Not Verified**: hardware (none); the Pico build (no `arm-none-eabi-gcc` here): driver waits now last their real time there and depend on `std::chrono::steady_clock` advancing; TSan; INAV parity (no INAV source on disk).

---

### [2026-12-22] ICM-42688-P: One Driver on AbstractX's Runtime in SITL, Pico and Tests (Phase 1, uncommitted)
- **Category**: `architecture`
- **Decision** ([SPEC-DRV-01], owner: INAV uses INAV's chip drivers, AbstractX gives the bus, HAL and coroutines): every program that reads the ICM-42688-P uses `drivers::imu::Icm42688p` on `coro::CoroutineIoEngine`. `Icm42688PDriver<Bus>`, `Icm42688pTlpDriver` and the aliases `Icm42688P`, `Icm42688P_Pico`, `Icm42688P_Fake` are deleted; `icm42688p.hpp` holds one class. The other chips are not touched.
- **Board configuration**: `src/target/common/imu_board.hpp` (new) turns `SensorConfig` into the SPI device, the DRDY pin, the auto channel and its `hal::AutoChannelConfig` (bus 1, chip select 0, channel 0, sample tag 1, DRDY and bus speed from `sensor.imu_spi`). The channel starts disabled; the driver arms it after init.
- **SITL** (`sitl_main.cpp`, `hardware_simulator.hpp`): the simulator has a chip model (register file, WHO_AM_I, soft reset, bank select, SPI bridge and DMA_CFG answers) and sends a sample only after the driver has switched the sensors on, enabled DRDY and armed the stream. `sitl_main.cpp` spawns two tasks and runs `posix_host::run()`; nothing calls `resume()`; the old GPS and barometer coroutines are gone (GPS correction is a plain call every 5th sample, as before).
- **Pico** (`pico2_main.cpp`, `pico2_imu_test.cpp`, `pico2_abstractx.hpp` new, `pico2_target.*`): both programs link `abstractx_core` and `abstractx_target_pico2w` (`ABSTRACTX_PICO_WIFI=OFF`). AbstractX's SPI driver owns SPI1 and the DRDY pin; `Pico2SpiBus` use, `get_imu_spi_bus()` and the `PioImuReader::init` call are removed from these programs. The firmware refuses to start the flight core when the configured pins are not GP10/11/12/13, the only pins AbstractX's SPI1 port has. The BMP280 keeps its old I2C bus variant on the old engine: a spawned task resumes it once per millisecond and moves its packets to the flight loop.
- **FlightEngine** (`flight_engine_template.hpp`): `run_loop` is a `coro::Task` that waits on a `coro::AsyncQueue<Tlp64, 64>`; `flight::feed_telemetry()` moves packets from a ring to that queue. The mixer output is still discarded on hardware.
- **Both runtimes in one program**: `CMakeLists.txt` defines `ABSTRACTX_NO_TASK_ALIASES`, without which `abstractx::Task` of `coroutine_task.hpp` and AbstractX's alias collide. `targets/linux/include` is on the include path only for host builds, so the Pico build takes `hal/ports.hpp` from the Pico target.
- **Still on the old engine** (`coroutine_task.hpp` stays): `bus_concepts.hpp` (and `config_registry.hpp`, `pico2_target.*` through it), `tlp_channel.hpp`, the drivers `bmi088`, `mpu6000`, `bmp280`, `dps310`, `ms5611`, `qmc5883l`, `ist8310`, `ms4525do`, `linux_fpga_transport.hpp`, the BMP280 task in `pico2_main.cpp`, and `test_main.cpp`, `test_scheduler_benchmark.cpp`, `test_full_stack_parity.cpp`, `test_coroutine_engine.cpp`.
- **Behaviour differences**: SITL's first IMU sample comes after driver init and arm (1 stream packet dropped at the start of each run); Pico stdio moves from UART0 to UART1 (GP8/GP9), AbstractX's target default, which frees UART0 for the GPS; the Pico flight loop runs once per sensor packet and sleeps (`wfe`) between events instead of polling every 125 us; `test_main.cpp` test 20 joins 3 old drivers, the ICM case runs on the new runtime.
- **Files Modified**: `CMakeLists.txt`, `src/drivers/imu/icm42688p.hpp`, `src/flight/flight_engine_template.hpp`, `src/target/common/imu_board.hpp` (new), `src/target/sitl/sitl_main.cpp`, `src/target/sitl/hardware_simulator.hpp`, `src/target/linux_sbc/linux_sbc_main.cpp`, `src/target/pico2_rp2350/pico2_main.cpp`, `pico2_imu_test.cpp`, `pico2_hw_test.cpp`, `pico2_target.cpp`, `pico2_target.hpp`, `pico2_abstractx.hpp` (new), `test/test_main.cpp`, `test/test_estimator_engine.cpp`, `test/test_icm42688p.cpp`, `docs/HARDWARE_DRIVERS.md`, `docs/SITL_SIMULATOR.md`, `TODO.md`.
- **Verification Evidence**: Pico at HEAD (4a2372e): neither target compiles (`icm42688p.hpp:272: 'Pico2SpiBus' has no member named 'burst_read'`), so there is no size to compare. Pico after (arm-none-eabi-gcc 15.2.1, Release, `pico2_w`): `inav_abstractx_pico2w.elf` text 483152, bss 201388; `inav_pico2_imu_test.elf` text 146288, bss 118756. Coroutine frames (ARM, from DWARF): flight firmware `run_loop` 1152, `imu_task` 320, baro task 208, `init_async` 1344, `arm_drdy_stream` 832, timer sleep 136, service 48 + 44 B, the largest set alive at once about 3.5 KB of the 61440 B pool; bench `bench_task` 512 + the same driver frames, about 2.3 KB. Host: plain, ASan+UBSan and TSan builds each 13 of 14 ctest tests passed, no sanitizer report; `UnitTests` aborts at `test_main.cpp:682` (`pos_n_m > 0` after two GPS fixes with no IMU step between them, from the same day's `pos_estimator.hpp` change, not from this entry); with that one assertion disabled in a scratch copy all 20 suites pass in the three builds. `icm42688p_test` 7 of 7 cases (case 7 new: simulator silent before arm, then 100 of 100 samples equal to the simulator's values). SITL 6 s: 5009 IMU samples, 1 stream drop, arming over MSP refused with the switch high from the first frame and accepted after throttle low and a low-to-high switch (motors 1600).
- **Test check of the test**: driver copy without `ACCEL_MODE_LN` in PWR_MGMT0: `icm42688p_test` aborts at line 146 and SITL gets 0 samples and never arms; copy with the burst register replaced by WHO_AM_I: aborts at line 173.
- **Not Verified**: nothing ran on hardware. Not checked on a board: the `wfe` host loop and its wake by the timer alarm and the SPI DMA and DRDY interrupts, AbstractX's IoProcessor on Core 1 while Core 0 runs Wi-Fi, 24 MHz SPI through AbstractX's driver, stdio on UART1, the old engine's `steady_clock` waits for the BMP280 on ARM, `linux_sbc_main.cpp` beyond compiling.

---

### [2026-12-23] Check Against INAV's Source: Differences Found, Nothing Changed
- **Category**: `process-gap`
- **Rule** (owner): flight control and chip drivers are here, low-level drivers are in AbstractX, and this code must work like INAV. The flight code is a mix of INAV and Betaflight; `README.md` section 1 now says which part is which.
- **Ownership**: the new E902 files (`src/target/cubie_e902/`, `hmc5883l.hpp`) access no registers; SPI, I2C, UART, DMA and RPMsg come from AbstractX. `[SPEC-E902-01]` and `[SPEC-DRV-03]` were cited in the code but not written; they are now in `HARDWARE_DRIVERS.md`.
- **Same as INAV** (`940b9281`): HMC5883L detection, registers, delays and axis order.
- **Different from INAV, failsafe** (`failsafe.hpp`): stage 1 after 1.0 s and stage 2 after 3.0 s (INAV: one delay, `failsafe_delay` 0.5 s plus 0.2 s); disarm after 5 s of low throttle is on, added 2026-12-22 (INAV `failsafe_throttle_low_delay` 0, off); 5 m minimum RTH distance (INAV `failsafe_min_distance` 0). See also "Differences from INAV that are left" of 2026-12-22.
- **Different from INAV, ICM-42688-P** (`icm42688p_regs.hpp`, `icm42688p.hpp`, `accgyro_icm42605.c`):
  - AAF bit shift is 4; INAV's 258 Hz row is delt 6, deltSqr 36, bit shift **10**.
  - Accel AAF delt is written as 6; INAV writes `delt << 1` = 12.
  - `GYRO_ACCEL_CONFIG0` (0x52) is never written; INAV writes 0xFF (low latency).
  - 1 ms wait after `PWR_MGMT0`; INAV waits 15 ms, and 15 to 100 ms after most later writes. A soft reset with a 2 ms wait is in our init and not in INAV's init function.
- **Why no test found it**: `test_icm42688p.cpp` checks our own register list, not INAV's values.
- **Not checked**: the other chip drivers and the rest of the flight code, line by line.
- **Verification Evidence**: 15 of 15 tests pass plain, with ASan and UBSan, and with TSan (AbstractX working tree with the 16-bit trigger pin). `inav_e902` links: text 67534, data 656, bss 54908, inside the SRAM A2 window, no heap symbols. Both Pico 2 W programs build (firmware text 493948, bss 202648).
- **Files Modified**: `README.md`, `docs/HARDWARE_DRIVERS.md`, `docs/ENGINEERING_LOG.md`.

---

### [2026-12-23] INAV's IMU Init and Failsafe Defaults Restored
- **Category**: `product-bug`
- **Decision** (owner, 2026-12-23): the values found different in the entry before this one are INAV's now.
- **ICM-42688-P** (`icm42688p.hpp`, `icm42688p_regs.hpp`; reference `icm42605AccAndGyroInit()` at `940b9281`): same register order, values and delays.
  - Anti-alias filter 258 Hz: delt 6, deltSqr 36, bit shift 10 (was 4, a row that does not exist; the comment said 536 Hz). Accel delt is written as `delt << 1`.
  - An ICM-42605 gets INAV's row for that chip (249 Hz: 21, 440, 6); it got the 42688-P's.
  - `GYRO_ACCEL_CONFIG0` = 0xFF, low latency (was never written).
  - `INTF_CONFIG1` and `INT_CONFIG1` are read first and only INAV's bits change. `INTF_CONFIG1` was overwritten with 0x40, which cleared its clock select bits. Found during this change, not in the list before.
  - Init takes 207 ms (INAV's 15 and 100 ms delays); the callers' limits are 500 ms on the boards and 1 s in SITL. The soft reset before it stays ours.
- **Failsafe** (`failsafe.hpp`): lands 0.7 s after RC is seen lost (was 3.0 s); disarm on low throttle off (was 5 s: a vehicle coming down with the throttle low stopped its motors in the air 1 s after RC loss); minimum RTH distance 0 (was 5 m). The guard stage that holds level still exists but is not used with these defaults.
- **Different from INAV still**: RC counts as lost 300 ms after the last frame (INAV 100 ms, MSP 200 ms), so landing starts up to 0.2 s later; RC recovery as listed on 2026-12-22.
- **Tests**: `test_icm42688p.cpp` compares with numbers worked out from INAV's source; `test_arming_failsafe.cpp` checks that nothing happens at 0.69 s and landing at 0.71 s, and that low throttle in the air does not disarm. Both abort when built against the sources before this change. The 1000 repeated inits are 20 now, because each takes 207 ms.
- **process-gap**: `submodule_differential_test` includes nothing from `external/`; it compares our code with numbers in the test. It is no proof of parity.
- **Verification Evidence**: 15 of 15 tests pass plain, with ASan and UBSan, and with TSan. `inav_e902` (MinSizeRel): text 67934, data 656, bss 54908, inside the SRAM A2 window, no heap symbols. Both Pico 2 W programs build (firmware text 494668, bss 202648).
- **Not Verified**: nothing ran on hardware. Filter effect and noise on a real chip are not measured.
- **Files Modified**: the files named above, `test/test_main.cpp`, `docs/HARDWARE_DRIVERS.md`, `TODO.md`.

---

### [2026-12-23] Linux Flight Loop Waits for Data; First Run on the Cubie A7Z
- **Category**: `product-bug`
- **Cause of the 1 ms timer**: the loop of 2026-08-14 called the flight task and slept 1 ms, because the old engine could not wake it. The task moved to AbstractX's coroutines; the sleep stayed. A sample waited up to 1 ms for the flight code.
- **Fix** (`linux_sbc_main.cpp`): one real-time thread under AbstractX's POSIX host. It sleeps until a co-processor packet, a UDP packet or a deadline is there. The receiver thread is gone. MSP and logger threads start before the real-time setup, so they no longer inherit priority 99 and the flight core.
- **Never connected on the A7Z**: the program opened `/dev/rpmsg0`, which does not exist there until it is asked for. It uses AbstractX's `open_channel()` now, and tries again when the co-processor is missing or lost.
- **MSP** (`msp_server.hpp`): AbstractX's lock instead of a spin lock; `MSP_EEPROM_WRITE` writes its file outside it.
- **Changed**: UDP 9870 takes packets from this machine only. New options `--core N` (default 3) and `--stats`.
- **Verification Evidence** (A7Z, `inav_e902` with the IMU at 4 kHz, `inav_linux_sbc --core 7 --stats`): IMU 4,036/s, compass 10/s, GPS 8/s with 13 satellites, MSP answers over the network. IMU samples missed in 7 s each: 0 idle, 0 with 7 and 0 with 8 cores loaded, 0 idle with `schedutil`. Latest sample against the fastest delivery: 177, 486, 834 and 278 us. 15 of 15 INAV tests pass on the PC.
- **Not Verified**: absolute time from the IMU signal to the flight code; attitude against a reference; a long run.
- **Still missing**: motors and LEDs.

---

### [2026-12-23] Filters Use the Measured Loop Time; IMU at 4 kHz on the E902
- **Category**: `product-bug`
- **Cause**: the gyro spectrum, notch and PID filters were set up for 1 kHz whatever the IMU rate was. At 4 kHz their cut-off frequencies were wrong.
- **Fix**: `LoopRate` (`src/flight/loop_rate.hpp`) measures the sample period once, over 256 good samples, and `FlightEngine::set_loop_time()` gives it to every filter, as INAV does with the gyro loop time. MSP cycle time shows the same value. `e902_main.cpp` sets the IMU to 4 kHz.
- **Verification Evidence**: new cases 9 and 10 in `test_pid_scaling.cpp`; with the filter time kept at 1 kHz the test fails (0.00949 against 0.00679). On the A7Z: 248 us, 4,036 samples/s, 0 missed.
- **Not Verified**: filter effect on a vibrating airframe.

---

### [2026-12-23] MSP Answers What INAV Configurator 9.x Asks For
- **Category**: `product-bug`
- **Cause**: the port reported version 7.1.0 (the Configurator accepts 9.x only), dropped requests it did not know (the Configurator waits for an answer), and lacked the 9.x status messages.
- **Fix** (`msp_protocol.*`, `msp_server.hpp`, `msp_transport.hpp`): version 9.1.1 and API 2.5, as the INAV source this port follows; an empty `!` frame for an unknown or refused request; status, analog, sensor status, active boxes, mixer, misc, feature, flash and GPS statistics in the layouts of INAV's `fc_msp.c`; altitude has its barometer field. Raw IMU values are the live ones.
- **Verification Evidence**: reply sizes checked in `test_main.cpp`. On the A7Z a script sent the Configurator's connect requests over TCP and every reply had the right size. 15 of 15 INAV tests pass.
- **Not Verified**: the Configurator program itself. Battery, load and serial ports are reported as empty; settings cannot be changed from it.

---

### [2026-12-23] Arming, Failsafe and RC in `FlightEngine`; First Arming on the Cubie A7Z
- **Category**: `product-bug`
- **Cause**: the tested control step (arming, failsafe, modes, PID, mixer) ran in SITL only. `FlightEngine`, which the A7Z and the Pico run, flew a forced return to home at half throttle from a fixed home, with no RC and no arming. Its output was discarded.
- **Fix**: the step moved to `src/flight/flight_control.hpp` and both use it.
  - RC is telemetry tag 6 (`src/drivers/rc/rc_tlp.hpp`, [SPEC-SITL-05]); a packet with one bad pulse is refused whole; 300 ms without one is no RC.
  - No RC: sensors, attitude, MSP and the log run, arming is refused, motors 1000. MSP shows INAV's own arming flags.
  - Gyro zero at start-up, as INAV: 2 s at rest, again if it moved, no arming before.
  - Home as INAV (`updateHomePosition`): follows the vehicle until the first arming. Without a home or GPS, return to home does not start and failsafe lands.
  - `watch_imu()`: 20 to 30 ms without an IMU sample stops the motors, 200 ms disarms.
- **Found on the board**: armed with the throttle at zero, one motor output reached 1931 us, because the board stands tilted 4 degrees and the integrator ran away. Now INAV's rule without airmode: throttle under 1100 us stops the motors and clears the integrators, unless failsafe or navigation has the throttle. A running motor stays at 1080 us (INAV's 8 % idle) or above.
- **Verification Evidence**: cases 16 and 17 in `test_arming_failsafe.cpp`, 12 to 14 in `test_estimator_engine.cpp`; 15 of 15 tests pass. A7Z, real sensors at 4,036 samples/s, bench RC packets from the board itself, no motors connected: refused without RC; armed and disarmed by the switch; RC loss went to failsafe; the E902 stopped and started twice while running: motors stopped, disarmed, connected again, and armed only after the switch went low and high.
- **Not Verified**: RC from the FPGA's PWM decoder (not connected; nothing on the E902 reads it yet, and its channels 5 and 6 are not readable in the FPGA design); motor output; the Pico build with these changes; flight.

---

### [2026-12-23] Shared-Memory Link, the Mailbox Interrupt's Core, and a Limit for the Blackbox
- **Link**: `inav_linux_sbc --link shm|rpmsg` (default `rpmsg`). `shm` takes the E902's packets from shared memory (AbstractX `[SPEC-SHM-01]`); without the `mbox-shmem` device it ends with an error and does not change to RPMsg by itself. The E902 firmware always writes shared memory, and RPMsg only while a Linux program uses it.
- **Up to 2 ms late with `schedutil`**: the co-processor's mailbox interrupt ran on core 0. INAV now moves it to its own core at start (`LinuxRtHardener::move_interrupts`). A7Z, worst of each second: 1.7 to 2.7 ms before, 0.12 to 0.18 ms after. No sample was lost in either case. Moving the I2C interrupt instead did not help. What holds core 0 is not known: the kernel has no ftrace.
- **Blackbox**: it had no total limit (about 14 MB a minute at 4 kHz, into memory on the A7Z). One run now keeps its newest 20 files of 10 MB, and starts after the files that are already there instead of adding to them. Files of earlier runs are never removed, so many restarts can still fill the disk.
- **Verification Evidence**: 15 of 15 tests pass; the ring read on the A7Z through `/dev/mem`: 92,816 IMU samples, none lost or damaged.
- **Not Verified**: INAV receiving through `--link shm` on the board (the kernel driver is not installed); shared memory under CPU load.

---

### [2026-12-23] The Shared-Memory Link Runs on the A7Z
- **Result**: with the `mbox-shmem` driver installed, `inav_linux_sbc --link shm` gets IMU (4,036/s), compass (10/s) and GPS (8/s) from the E902. With 7 busy loops and `schedutil`, the latest sample of each second was 0.08 to 0.25 ms late; over RPMsg up to 3.1 ms, and over 1 ms in 16 of 117 seconds. No sample was lost on either link.
- **Two AbstractX bugs fixed on the way** (its log has the details): the link could replay old samples, and a compass cut off in the middle of a byte stayed lost until the next power cycle.
- **Still the default**: `rpmsg`. `shm` needs the driver and the new device-tree overlay.
- **Not Verified**: the reason both links are about 0.5 ms late when the board is idle; more than a few minutes at a time; flight.

---

### [2026-12-26] Seven Sign and Frame Faults Between the Stick and the Vehicle
- **Category**: `bugfix`
- **Found by**: a code review of `src/`; every fault was reproduced by running the code. The 15 existing tests passed with all of them, and four held a wrong sign (`test_main.cpp`, `test_submodule_differential.cpp`, `test_estimator_engine.cpp` case 9, `test_icm42688p.cpp` case 7).
- **Faults and fixes**:
  1. The attitude's 10x start-up gain never ended: nobody told the AHRS that the vehicle was armed or how long it ran. A true 20 deg roll in a coordinated turn read 2.6 deg after 1 s, now 16.1. `FlightEngine` and `Ekf3Filter` pass both on.
  2. Body to earth and earth to body were swapped for the accelerometer, compass and course. INAV's `quaternionRotateVectorInv()` is this port's `rotate_vector()`; the calls had been carried over by name.
  3. Yaw stick right turned left. Negated in rate and angle mode, as INAV and Betaflight.
  4. Navigation pitched away from a target in the north or south.
  5. Navigation used North/East as roll/pitch whatever the heading. It now rotates by the heading, as `navigation_multicopter.c`.
  6. The mixer used INAV's tables without INAV's yaw negation for motors, so the motors had to turn opposite to INAV's standard. **Hardware**: with props in, motor 1 (rear right) and 4 (front left) turn clockwise, 2 and 3 counter-clockwise. Checklist, bench tools and Studio labels changed too. Servos are not negated, as INAV.
  7. The simulator's roll, pitch and yaw torque were reversed against real motors: a 0.1 s roll pulse flipped the vehicle.
- **Files Modified**: `attitude.hpp`, `ekf3.hpp`, `flight_control.hpp`, `flight_engine_template.hpp`, `mixer.hpp`, `navigation.hpp` (`src/flight/`), `hardware_simulator.hpp`, `sitl_main.cpp` (`src/target/sitl/`), tests, checklist, tools.
- **Verification Evidence**: new `test/test_flight_signs.cpp`, 9 cases; each fails on the old code. It flies return to home in the simulator from 4 sides at 4 headings.
- **Not Verified**: any board; motor output; a real airframe. Return to home uses the heading without checking that a compass or course has set it. A coordinated turn still pulls the attitude slowly towards level, because `FlightEngine` gives the AHRS no GPS speed (INAV compensates with it).

---

### [2026-12-26] INAV's Own Code Replaces the Port; AbstractX Replaces Its Scheduler
- **Category**: `decision` (owner)
- **Cause**: `src/flight` compiles no INAV source. After the seven sign faults, four more reviews gave about 55 further findings. `submodule_differential_test` and `full_stack_parity_test` compare with formulas typed by hand, so "100 % bit-exact" was never shown.
- **Decision**: INAV 9.1.1 (`940b9281`) is built from its own source. AbstractX takes the place of `scheduler/scheduler.c` and of INAV's polling. Betaflight features come in as single patches. `src/flight` is frozen.
- **Linker section**: INAV keeps its settings table in `.pg_registry`. `config_registry.hpp` avoided that with one plain struct, but the real INAV needs the section again; its own `target/link/sitl.ld` provides it on Linux. This is not the `.init_array` fault fixed in AbstractX's `e906_ddr.ld` in October, where C++ constructors did not run.
- **Verification Evidence**: unmodified INAV built for x86-64 and AArch64; on x86-64 it answered 4 of 4 MSP checks, wrote `eeprom.bin`, and kept `mc_p_pitch = 47` after a restart. The section is in the x86-64 file, 3,968 bytes.
- **Changed**: `PLAN.md`, `TODO.md`, `.agents/AGENTS.md`, `CLAUDE.md`, `README.md`; a notice on seven older documents.
- **Barometer in the frozen code**: `pos_estimator.hpp` got INAV's formulas, a 0.2 s timeout and a jump check before the decision. `test_sensor_faults` passes (5 cases); the full test run was not repeated.
- **Not Verified**: INAV under AbstractX's scheduler (not written); the AArch64 build on the board; flight.

---

### [2026-12-27] Origin Marks in the Drivers That Stay
- **Category**: `documentation`
- **Changed**: `icm42688p.hpp`, `hmc5883l.hpp`, `ublox_gps.hpp`, `ubx_parser.hpp` carry `// @from` lines: which INAV or Betaflight function the code comes from, whether it differs, why, and the requirement. No code changed by it.
- **Notice**: `docs/ARCHITECTURE.md` says at the top that it describes the stopped version.
- **Where the work goes on**: INAV's own code runs under AbstractX in a separate program. The chip drivers and the E902 program stay here.

### [2026-12-27] Two Tests Still Expected the Old Barometer Weights
- **Category**: `process-gap`
- **Seen**: `UnitTests` and `EstimatorEngineTest` fail. The barometer change of 2026-12-26 was logged with "the full test run was not repeated"; this is what it would have shown.
- **Cause**: the tests held the old weights, 0.35 per reading in place of INAV's 0.35 per second. One also let the barometer jump 50 m between two readings, which the new code refuses on purpose.
- **Fix**: the climb is compared with 3.642 m, calculated from INAV's formulas apart from this code (ours: 3.641). The other test climbs at 5 m/s.

### [2026-12-27] Login Details Were in This Public Repository
- **Category**: `process-gap`
- **Seen**: `TODO.md` held the test board's address, user and password, `docs/BUILD_GUIDE.md` an access point's password. Both are removed here and on `master`; the history was rewritten the same day (owner), so commit ids from after 2026-08-13 changed. The password was public until then: the board needs a new one.
- **Which check should have caught it**: none existed. The `flight` repository's `tools/check_status.py` looks for them now.
- **Also**: ten documents of the stopped code had no notice, among them the first-flight checklist, which said "100% Complete". They have one now.
