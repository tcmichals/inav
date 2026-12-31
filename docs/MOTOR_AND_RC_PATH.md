# Motor and RC path
<!-- @impl [SPEC-FLIGHT-23] flight docs/SPECIFICATION.md: rows D5 and D6 of FLIGHT_READY.md -->
From INAV to the ESCs, and from the receiver to INAV: who does what, every way it stops, and how it starts again. The requirements are [SPEC-IR-34] and [SPEC-IR-35] in [SPECIFICATION.md](SPECIFICATION.md).

**Shown so far**: in simulation, with the E902's own code and the real FPGA design. **Not shown**: anything on the board, with an ESC or a receiver.

## Motors
| Step | Who | What |
| :--- | :--- | :--- |
| 1 | INAV on Linux, each control step (500 us) | a packet with four DShot values: 0 is stop, 48 to 2047 run; whether INAV is armed; and INAV's number of the command, so that the E902 counts a missing one ([SPEC-IR-39]). Its time stamp is the one of the IMU sample behind it |
| 2 | shared memory | 32 places. Linux never waits; when the E902 is late the oldest are lost |
| 3 | E902, looks every 50 us | takes the newest, checks it, sends it to the FPGA in one SPI packet with a checksum |
| 4 | FPGA | keeps the four values, sends DShot600 frames 1000 times a second |
| 5 | ESCs | run the motor |

### What stops the motors
| What happens | What stops them | After | Start again |
| :--- | :--- | :--- | :--- |
| Arm switch off, not in a failsafe | INAV sends 0 | 0.25 to 0.4 s | arm again |
| **Arm switch off during a failsafe** | **nothing until RC is back and roll, pitch or yaw is moved**; then INAV. The owner keeps this ([SPEC-IR-21]) | within 1 s of the stick | arm again |
| INAV, Linux or its flight thread stops | FPGA | 20 ms | by itself, with the next command. After 0.2 s without IMU data INAV disarms: arm again |
| No IMU data | INAV makes no command, FPGA | 20 ms | the same |
| INAV sees that it has landed, or its failsafe ends | INAV sends 0 | at once | arm again |
| E902 stops or starts again | FPGA | 20 ms | gone for less than 0.2 s: by itself, 190 ms cost 2.5 m of height. Longer: INAV has disarmed, **it falls** |
| Cable between E902 and FPGA off, or any one wire of it | FPGA | 20 ms | gone for less than 0.16 s: by itself. Longer (0.16 to 0.2 s, depending on the moment): the E902 sends stop and tells INAV, **INAV disarms**. The pilot arms again |
| FPGA starts again | its outputs are off after a start | at once | the same; the E902 looks every 20 ms and switches the outputs on |
| INAV sends a value of 1 to 47 or above 2047 | the E902 refuses the whole packet; FPGA if no good one follows | 20 ms | with the next good command |
| The command's IMU sample is older than 10 ms | the same | 20 ms | the same |
| Cable from FPGA to ESC broken | the ESC itself. **Not known: to be measured (M3)** | | |

After 0.2 s nothing starts by itself, whichever part was gone: the aircraft may lie on the ground by then. INAV does not notice that the FPGA is gone;
the E902 does, holds the motors and tells INAV, which disarms ([SPEC-IR-34]). So the hold does not depend on the E902's memory: an E902 that starts again meets a disarmed INAV, and passes nothing before the FPGA has answered. How long the real E902 needs to start is not measured; if it is more than 0.2 s, an E902 that restarts in flight is a crash.

A motor can start again in the air by itself after a gap of less than 0.2 s. That is wanted: the simulated aircraft lost less than 1 m of height after 50 ms. The simulated motors start at once; whether a real ESC does is not known (M5).

The E902 never repeats a command. The FPGA does repeat the last one, for at most 20 ms.

## RC
| Step | Who | What |
| :--- | :--- | :--- |
| 1 | receiver | six wires with a pulse of 1000 to 2000 us, 50 times a second |
| 2 | FPGA | measures each pulse, and marks a wire as bad: no pulse, too short, too long |
| 3 | E902, every 20 ms | reads the six values; all good: one packet to INAV; one bad: no packet |
| 4 | INAV | sticks and switches; judges the range itself |

### What each loss does
| What happens | Seen by | Then |
| :--- | :--- | :--- |
| Receiver without power, all wires dead | FPGA marks them | no packet; INAV's failsafe after 0.9 s: return home. Gaps up to 0.8 s do nothing. Nothing stops the motors before a landing ([SPEC-IR-22]) |
| One wire broken | FPGA marks it | the same: a flight with half the sticks is worse |
| E902 or FPGA stops | no packet | the same, but the motors have stopped already |
| Transmitter off, receiver stops sending | FPGA | the same |
| **Transmitter off, receiver repeats the last sticks** | **nobody** | it flies on. The receiver must be set up not to do that ([SPEC-IR-32], M7) |
| RC comes back | INAV | goes on with the failsafe until roll, pitch and yaw together are more than 50 us from the middle |
