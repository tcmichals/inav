# Architecture

## The idea
The same flight program on Linux, on an RTOS, on a bare chip and across several processors. Only three things change from one to the next: who
waits, how a packet travels, and which processor reads the sensors. The flight code does not see the difference.

| Layer | What it does | Changes with the platform? |
| :--- | :--- | :--- |
| Flying: INAV, moving to C++ part by part | filters, attitude, control, navigation, failsafe | no |
| Flow: AbstractX coroutines (`src/abx_scheduler.cpp`) | waits for a packet or a time, then calls the flying code in a fixed order | no |
| Packets: 64 bytes, one layout (`src/packets.hpp`) | sensors and RC in, motors out | no |
| Host: AbstractX | the only place that sleeps: `ppoll` on Linux, a task on FreeRTOS, the main loop on a bare chip | yes, small |
| Link: AbstractX | shared memory, SPI, or a queue in the same program | yes, chosen by CMake |
| Chip drivers: coroutines | set up and read the chips | no; they may run on another processor |

## Goal
Bring coroutines and multiprocessor systems to INAV and Betaflight. Both were built around one loop on one processor (owner, 2026-12-26).

| Work | Cubie A7Z | Pico 2 (plan, not tried) |
| :--- | :--- | :--- |
| Motor signals, stop after 20 ms without a command | FPGA | PIO |
| Reading sensors and RC | E902 | second core |
| Gyro, control, navigation | one Linux core of its own | first core |
| Logs and settings to storage | another Linux core | coroutine, SPI with DMA, to a separate chip (recommended, not decided) |
| Configurator, telemetry, video | other Linux cores | second core; no video |

Between them only packets travel. Work moves to another processor by changing where its packets go.

## How INAV, Betaflight and ArduPilot do it, and what differs here
| Question | INAV, Betaflight | ArduPilot | Here |
| :--- | :--- | :--- | :--- |
| Who decides what runs | a loop that looks at every task | a scheduler, plus threads of the platform's layer | the packet that arrives, or a time |
| What an interrupt does | differs per driver: sets flags, starts DMA, sometimes reads the chip | belongs to the platform's layer | finishes the transfer and wakes a coroutine; nothing else |
| Linux and microcontroller | INAV on Linux is a simulator with its own `#if` parts | one layer per platform, each with its own threads and timing | the same coroutines; only the host differs |
| A second processor | not foreseen | special firmware for it | the driver coroutine runs there, the packet stays the same |

The ArduPilot column is general knowledge; its source was not read for this document.

## Rules that keep it so
1. Flight code never runs in an interrupt and never waits while armed. INAV's own `delay()` calls stay in start-up, the CLI and saving.
2. All flight code runs on one thread, so its data needs no locks. Another processor or thread shares only packets.
3. Gyro first, then control, on the same packet.
4. A task that must notice missing data also has a time limit.
5. No `#ifdef` for a platform: CMake chooses the host, the link and the drivers.

## The Linux problem and how it is solved
Linux can hold a program back for milliseconds: another program runs, an interrupt sits on the same core, or the clock speed changes. A
microcontroller does not do this. On the Cubie A7Z:

| Cause | Answer | Evidence or state |
| :--- | :--- | :--- |
| Linux reads the IMU itself and is late | the E902 reads it on the chip's own signal and sends the packet | at 7 loaded cores 57 us typical, 90 us worst; a plain Linux SPI read took 103 us, 322 us worst (2026-12-23) |
| Waking through the kernel (RPMsg) is late | a buffer in shared memory | 0.25 ms at most, against 3.1 ms, 7 cores loaded |
| Other work on the same core | the flight thread gets its own core | done for the earlier program; to do for this one |
| Kernel interrupts on that core | moved to another core at start | cause of 2 ms delays with RPMsg; to do |
| Writing logs or settings to disk | another thread on another core writes; the flight thread only queues a block ([SPEC-FLIGHT-20]) | to do; the trace file is still written on the flight thread |
| The flight thread is held up and packets pile up | all go into the gyro average, then one control step ([SPEC-IR-11]) | flights with pauses of 2 to 15 ms |
| The network does not take a message | the message is lost, nobody waits ([SPEC-IR-12]) | tested on the PC with a silent and a vanishing client |
| INAV saves its settings | only while disarmed; it still holds the flight thread | to do: another thread |
| INAV's blackbox writes a file | on the flight thread (`blackbox_io.c`) | to do, before the first flight with a log |
| Linux stops completely | the FPGA stops the motors 20 ms after the last command | rule; to be tested on the board with this program |
| Nobody sees a delay | every INAV task and IMU to motor command are in the profiler | works on the PC |

## Slow functions: find them with the profiler, fix them with coroutines
All flight code shares one thread, so a long function delays the next IMU packet. The way to deal with it:

1. **Find it**: AbstractX's profiler gives every INAV task its typical, 99 % and worst time (`INAV_TRACE`, `tools/read_trace.py`).
2. **Fix it**, the simplest that works:
   * waiting inside it: `co_await` the time or the packet instead;
   * long calculation or output (blackbox, telemetry, settings): a coroutine that does a piece, lets waiting packets go first, and continues;
   * still too long: move it to another thread or processor and exchange packets.
3. **Show it**: the profiler's numbers before and after.

INAV's C functions can not pause in the middle. So a function that is too slow is a reason to move that part to C++ ([SPEC-FLIGHT-18]).
Gyro and control are never split: they use one packet from start to end. A split function must not leave half-changed data for others to read.

On the PC no task is slow today: the control task takes 3.3 us and the IMU packets are 250 us apart. The A7Z is not measured.

## State of each platform
| Platform | AbstractX | This flight program |
| :--- | :--- | :--- |
| Linux PC, simulator | runs | runs, 17 flights |
| Cubie A7Z: Linux and E902 | both run | not yet (stage 2 and 3) |
| Pico 2, ESP32-P4, FreeRTOS | targets and a host exist | not tried |

A bare chip also needs INAV's settings section in its linker script ([SPEC-FLIGHT-15] item 5) and room for INAV; neither was checked.
