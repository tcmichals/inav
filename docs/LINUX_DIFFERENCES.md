# What INAV's Linux Build Does Differently
INAV's code asks `SITL_BUILD` at the places below, and `target/SITL/target.h` switches parts off. [SPEC-IR-27]. The test `linux_differences` compares the
number of places in each file with INAV's source, so a new one after an update of INAV is noticed. Read by hand 2026-12-27, INAV 9.1.1.

States: **same** = no difference in what it does. **ours** = our code takes the place. **not used** = the aircraft has no such part.
**owner** = something is missing or different, and the owner has to accept it.

| File | Places | What is different | State |
| :--- | ---: | :--- | :--- |
| `blackbox/blackbox.c` | 1 | device FILE exists | ours [SPEC-IR-23] |
| `blackbox/blackbox_io.c` | 11 | device FILE exists | ours [SPEC-IR-23] |
| `blackbox/blackbox_io.h` | 1 | device FILE exists | ours [SPEC-IR-23] |
| `build/atomic.h` | 1 | no interrupts to hold off. INAV uses it for timers, the I2C and USB drivers and CRSF telemetry; none of them is in this build | not used |
| `build/debug.h` | 1 | debug output | same |
| `cms/cms.c` | 1 | size of a pointer | same |
| `common/bitarray.c` | 1 | C instead of an ARM instruction | same |
| `common/log.c` | 1 | log goes to stderr | ours: never holds up the flight [SPEC-IR-30] |
| `common/maths.c` | 1 | three vector functions in C instead of ARM's library | same |
| `common/maths.h` | 1 | the same three | same |
| `common/time.c` | 2 | date and time from Linux, not from GPS. A board without network and clock battery says 1970 in the blackbox | accepted for now (owner, 2026-12-27) |
| `common/utils.h` | 1 | memory sections | same |
| `config/config_eeprom.c` | 2 | holds the DShot signal while flash is written; here writing never stops the flight thread | ours [SPEC-IR-26] |
| `drivers/accgyro/accgyro.c` | 1 | interrupt of the IMU chip | ours: packets |
| `drivers/adc.c` | 1 | no analog inputs | ours: battery packets [SPEC-IR-31]. **On the board nothing sends them yet** |
| `drivers/bus.c` | 3 | no SPI or I2C buses | ours: packets |
| `drivers/exti.c` | 1 | interrupts from pins | not used |
| `drivers/io.c` | 1 | pins | not used |
| `drivers/io.h` | 1 | pins | not used |
| `drivers/pwm_mapping.c` | 1 | which timer drives which motor | ours: motor packet |
| `drivers/pwm_output.c` | 1 | motor and servo signals | ours: motor packet |
| `drivers/serial_tcp.c` | 1 | serial ports are network ports without a password | ours, the whole file [SPEC-IR-28] [SPEC-IR-36] |
| `drivers/stack_check.c` | 1 | no check of the stack's size; Linux ends a program whose stack is full | same |
| `drivers/timer.h` | 2 | timers | not used |
| `drivers/timer_def.h` | 1 | timers | not used |
| `fc/cli.c` | 4 | `status` shows no processor and analog values | same |
| `fc/config.c` | 2 | empty instruction | same |
| `fc/fc_core.c` | 3 | gyro filter and attitude only when the simulator's lock is free | ours: `lockMainPID` always says yes |
| `fc/fc_init.c` | 6 | no motor output is set up, so its failure can not stop arming | ours: the FPGA has the outputs. **It does not report a fault yet** |
| `fc/fc_msp.c` | 5 | timer outputs can not be listed or changed from the configurator | not used |
| `fc/fc_tasks.c` | 2 | serial proxy | not used |
| `flight/imu.c` | 1 | the attitude can be set from outside | ours: the message for it is refused [SPEC-IR-12] |
| `flight/imu.h` | 1 | the same | ours [SPEC-IR-12] |
| `flight/kalman.c` | 2 | square root in C | not used: the filter is off, see below |
| `flight/mixer.c` | 3 | `writeMotors` does nothing | ours: motor packet; `stopMotors` too, because its call of `writeMotors` inside the file can not be replaced |
| `flight/servos.c` | 1 | `writeServos` does nothing: **no servos** | accepted (owner, 2026-12-27) |
| `io/serial.c` | 2 | serial ports are network ports | see `drivers/serial_tcp.c` |
| `main.c` | 3 | program arguments, serial proxy | same |
| `scheduler/scheduler.c` | 8 | sleeps between tasks | ours: AbstractX [SPEC-IR-03] |
| `sensors/barometer.h` | 1 | a function for simulators | not used |
| `sensors/compass.c` | 1 | says every compass is calibrated | ours [SPEC-IR-22] |
| `sensors/gyro.h` | 1 | header of ARM's library | same |
| `target/SITL/serial_proxy.c` | 1 | serial proxy | not used |
| `target/SITL/serial_proxy.h` | 1 | serial proxy | not used |
| `target/common_post.h` | 1 | INAV's dynamic notch filter is off (`USE_DYNAMIC_FILTERS`) | ours [SPEC-IR-09] |

## Switched off in `target/SITL/target.h`
| What | State |
| :--- | :--- |
| Telemetry over the radio: CRSF, SmartPort, FrSky, HoTT, IBUS, Jeti, SRXL, GHST. The pilot sees no battery or GPS data on the transmitter | after the first hover (owner, 2026-12-27) |
| `USE_GYRO_KALMAN` ("strange behaviour under x86" says INAV): stays off [SPEC-IR-10]; `USE_ADAPTIVE_FILTER` | accepted (owner, 2026-12-27) |
| Barometer: only INAV's false one exists. The aircraft has none | accepted (owner, 2026-12-26 and 2026-12-27) |
| LED strip, dashboard, camera control, VTX Tramp, ESC programming through the flight controller, PPM and PWM inputs, USB port | accepted (owner, 2026-12-27) |
