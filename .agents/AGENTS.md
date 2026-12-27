# Workspace Rules for `tcmichals/inav`

## Communication & Documentation Style Guidelines
1. **Direct Yes/No**: Start technical answers with a direct, unambiguous "Yes" or "No".
2. **Raw Facts & Data**: Provide pure technical facts, code links, exact numbers, hardware specs, memory numbers, and timing metrics. Truthful with facts at all times.
3. **Critical Thinking & Trade-Offs**: Include objective evaluation of hardware constraints, trade-offs, and edge cases without hype or marketing spin.
4. **Professional, Respectful & Humble Tone**: Strictly neutral, constructive, and respectful. Never use arrogant, condescending, dismissive, or derogatory phrasing when describing or comparing systems, architectures, or other open-source projects (ArduPilot, PX4, INAV, Betaflight). State trade-offs objectively without being an asshole.
5. **Git Commit Freeze**: **Do NOT execute `git commit` or `git push`** until explicitly instructed by the user. Keep all work live in the local working tree.
6. **Mandatory Engineering Log Updates**: All architectural decisions, bug fixes, upstream parity ports, and hardware platform changes MUST be logged in [`docs/ENGINEERING_LOG.md`](../docs/ENGINEERING_LOG.md) following the standardized chronicle format defined in [`.agents/skills/engineering-log/SKILL.md`](skills/engineering-log/SKILL.md).
7. **Single TODO.md Master Roadmap Mandate**: Maintain strictly ONE authoritative `TODO.md` in the project root (`TODO.md`). Never create fragmented, secondary, or per-feature todo documents (e.g. `todo.txt`, `TODO_PHASE2.md`). All milestones, active hardware integration tasks, multi-repo links, and roadmap items MUST reside exclusively within `TODO.md`.
8. **Strict AbstractX Isolation Mandate (Zero Unapproved AbstractX Git Actions)**: Never execute git commits, pushes, or code modifications inside `AbstractX` (the `tcmichals/flight` workspace copy or any other checkout) unless explicitly requested and authorized by the user. All commits and working tree operations MUST be strictly scoped to `tcmichals/inav`.

## Flight Code Rules
Set 2026-12-26; they replace the porting rules. The full text is `[SPEC-FLIGHT-15]` to `[SPEC-FLIGHT-17]` in `tcmichals/flight`; the stages are in [`PLAN.md`](../PLAN.md).
1. **INAV's own C code flies the aircraft**, at one pinned version. Parts move to modern C++ one at a time, each compared with the original (`flight` [SPEC-FLIGHT-18]). `src/flight` here stays frozen; its code may be a starting point for such a part.
2. **AbstractX replaces the looping**: INAV's scheduler, polling and waits become coroutines that call INAV's own functions. AbstractX makes no flight decision.
3. **Changes to INAV are patches**: one purpose each, with the reason, a test and a way to turn it off.
4. **Betaflight features come in one at a time**: check first whether INAV already has it; default off; before/after comparison.
5. **"Same as INAV" needs the real INAV**: claim it only with a test that compiles or runs the pinned source. Hand-typed formulas are not evidence. Never write "100 %", "bit-exact" or "complete" about flight behaviour otherwise.
6. **Every signal between AbstractX and INAV has a written contract**: units, direction, rate, and what happens when it stops. Write the contract and its test before the code.
7. **`src/flight` is frozen**: kept for comparison, no new features, never connected to motors.
8. **Done means run**: say what was run, on what, and what was not checked.

## Architectural & Design Rules
1. **Unified 64-Byte (512-bit) TLP Standard & Zynq BRAM Ingestion**: All hardware targets (Linux SBC, microcontrollers, and FPGA) standardize strictly on the unified 64-byte (512-bit) `asp_tlp64_t` packet format. This achieves exact 64-byte cache-line alignment on ARM Cortex-A55/A9 cores (~80 ns copy), fits cleanly into 512-byte VirtIO RPMsg buffers (8 TLPs/slot) without ring fragmentation, and maps directly into QMTECH Zynq-7020 dual 8 KiB PL BRAM FIFOs (`asp_axi_lite_bridge.sv` via `M_AXI_GP0` / `/dev/uio0`) for single-cycle 512-bit crossbar switching.
2. **Concurrent Asynchronous Waits & Zero Sequential Blind Sleeps (`when_any` / `when_all`)**: Never implement legacy sequential blind delays (e.g. `start_conversion()` followed by a blind `sleep(10ms)` followed by a blocking `read()`). All asynchronous hardware drivers (SPI DMA, I2C, UART, Barometer, Magnetometer, GPS, RC Receiver) MUST use concurrent parallel combinators:
   - **`when_any(hardware_io_task, timeout_task)` (`||`)**: Every hardware transaction must race concurrently against an explicit safety watchdog timer (`sleep_ms` / `sleep_us`) to prevent bus lockups and achieve minimum latency (immediate return upon DMA completion).
   - **`when_all(sensor1_task, sensor2_task)` (`&&`)**: Multi-sensor synchronization (e.g. Dual-IMU redundancy, EKF multi-sensor epochs) must execute concurrently across independent hardware channels and join without sequential CPU stalling.
3. **Sensor Physical Delays & Non-Blocking Coroutine Pends (`co_await sleep_ms / async_io`)**:
   - **Sensors Have Inherent Delays, But the System Never Pends On One Thing**: When a sensor requires physical settling time, reset duration, or ADC conversion latency (e.g. MS5611 9.04ms delta-sigma integration, ICM-42688-P 2ms oscillator lock, BMP280 filter delay, BMI088 50ms power-up), the delay is scoped strictly to that specific sensor's coroutine. The driver MUST yield as a C++20 coroutine (`co_await sleep_ms()` / `co_await sleep_us()`).
   - **Zero Priority Inversion & Full I/O Concurrency**: Suspending a specific sensor task to satisfy its physical delay must NEVER block the CPU or hold up independent I/O channels. While one sensor is pending its delay, all other subsystems (8kHz IMU sampling, PID loop, DShot motor output, CRSF RC receiver, GPS UART, Telemetry, Blackbox logging, and other sensor inits) MUST continue executing concurrently without interruption.
   - **Parallel Boot Initialization (`when_all`)**: All subsystem initialization sequences (`async_init`) must execute concurrently via `when_all` so total boot latency equals $\max(\text{sensor delays})$ rather than $\sum(\text{sensor delays})$.
4. **AbstractX API Mandate — Zero Polling Loops (`while/for` Register Elimination)**:
   - All legacy busy-waiting loops (e.g. `while(!ready) wait()`, `delay_ms()`, sequential register spins, and synchronous task queues) are strictly eliminated.
   - The system exclusively uses the **AbstractX C++20 API**: non-blocking stackless coroutines yielding via `co_await tlp_channel.async_transaction()`, lock-free 64-byte PCIe TLP frames (`Tlp64`), concurrent watchdog racing via `when_any(||)`, and multi-channel joins via `when_all(&&)`.
   - This architectural model is enforced uniformly across all four heterogeneous target platforms:
     * **Allwinner Cubie A5E**: PREEMPT_RT Linux host + RISC-V E906 co-processor via RPMsg / VirtIO.
     * **RP2350 Pico 2 W**: Dual Cortex-M33 + PIO hardware offloading (DShot, CRSF, IMU burst).
     * **QMTECH Zynq / FPGA**: Single-cycle 64-byte parallel PCIe/AXI TLP DMA streaming directly to SPSC rings.
     * **ESP32-P4**: MIPI-CSI optical flow vision pipeline + dual-core RISC-V coroutine reactor.
5. **Queue Naming & Concurrency Invariant Mandate (Zero Misleading 'SPSC' on Multi-Producer Contexts)**:
   - A single `SpscRing` is mathematically and architecturally valid **ONLY** when there is strictly **ONE** writer and **ONE** reader (point-to-point).
   - Never share a single `SpscRing` among multiple producers (e.g. Core 0 I/O processor, PIO DMA, and Core 1 coroutines/ISRs). Doing so causes silent race conditions on `head_`, leading to torn writes and corrupted frames.
   - **Mandatory Naming & Implementation Standards**:
     * **Point-to-Point (1 Producer : 1 Consumer)**: Name explicitly as `SpscTlpChannel` or `DedicatedSpscRing`.
     * **Multi-Producer (N Producers : 1 Consumer)**: Name explicitly as `MpscEventQueue` (`MpscTlpRing`) using atomic ticket reservation, interrupt locks, or hardware spinlocks (`push_from_isr`).
     * **Array of Dedicated Channels**: Name as `TlpChannelMultiplexer` or `SpscChannelArray<N>` where each producer has a private index `[0..N-1]` drained round-robin by the consumer with zero contention.
6. **AbstractX Single-Source-of-Truth Mandate (Zero Code Duplication)**:
   - Never duplicate platform abstractions, reactor event loops, hardware abstraction layers (HAL), inter-core bridges, socket transports, or low-level bus drivers (SPI, I2C, UART, GPIO, DMA, timers) inside `tcmichals/inav`.
   - **Chip drivers belong here, in inav**: `[SPEC-DRV-01]` in [`docs/HARDWARE_DRIVERS.md`](../docs/HARDWARE_DRIVERS.md). AbstractX's `applib/` chip drivers are prototypes: never use them here. Who owns what: `[SPEC-FLIGHT-05]` (`tcmichals/flight`).
   - All such platform primitives belong exclusively in `AbstractX` (provided by the `tcmichals/flight` workspace; no copy or submodule here).
   - If an architectural component, transport awaiter, bridge protocol, or driver capability is needed by INAV, it must be implemented or extended directly in `AbstractX` and consumed by INAV via header/library inclusion. INAV's scope is strictly chip drivers, flight control dynamics, navigation state machines, filtering mathematics, failsafe, and avionics safety.


## Testing & Quality Assurance Rules
1. **Test against the original**: flight behaviour is tested by running the pinned INAV in the simulator. A test of a sign or a unit starts from the physical movement, not from what the code returns today.
2. **A test must be able to fail**: show once that it fails with the fault put back.
3. **Data loss is tested** for every sensor, for RC and for motor commands.
4. **Drivers and packets** keep unit tests in this repository (`cmake --workflow --preset sitl` from the workspace root).
5. `submodule_differential_test` and `full_stack_parity_test` do not read INAV's source. They are not evidence that anything matches INAV.

## Safety-Critical & MISRA C++ Coding Rules
1. **MISRA C++ Standard Adherence (MISRA C++:2008 / MISRA C++:2023)**:
   - **Zero Dynamic Allocation**: No `malloc`, `free`, `new`, or `delete` in the flight execution path.
   - **Fixed-Width Types**: Mandatory use of explicit `<cstdint>` types (`uint8_t`, `int16_t`, `uint32_t`, `uint64_t`, `float`, `double`). No naked `int`, `short`, `long`, or `char`.
   - **Explicit Type Casting**: All numeric conversions must use explicit `static_cast<T>()`. No implicit narrowing conversions (`-Wconversion -Werror=vla`).
   - **Bounds Safety**: No raw unbounded pointer arithmetic. Use `std::span` and compile-time `std::array` with explicit size constraints.
   - **Const-Correctness & Noexcept**: All non-modifying functions and methods must be declared `const noexcept`.
2. **NASA/JPL "Power of 10" & DO-178C Avionics Principles**:
   - **Bounded Execution (WCET) & Zero Recursion**: Strictly no recursion. All loops must have a fixed, compile-time upper iteration bound ($N \le \text{MAX\_ITER}$) to ensure deterministic Worst-Case Execution Time.
   - **Check All Return Values (`[[nodiscard]]`)**: All functions returning status, validation results, or error codes must be annotated with `[[nodiscard]]` and checked by the caller.
   - **Defensive Boundary Validation**: All external sensor and RC inputs must be sanitized, range-checked, and glitch-gated (e.g. RC 1000–2000 µs clamping, GPS HDOP gating, Baro spike filters) before mathematical consumption.
   - **Fail-Safe Defaults**: All state machines, arming flags, and actuator setpoints must initialize and recover to a deterministic, safe state (disarmed / level descent) upon sensor loss or communication timeout.




