# Changes to INAV
Patches: none.

Left out of the build (INAV's files stay as they are):
| INAV file | Replaced by | Why |
| :--- | :--- | :--- |
| `scheduler/scheduler.c` | `src/scheduler_abx.c`, `src/abx_scheduler.cpp` | AbstractX decides what runs |
| `target/SITL/config.c` | `targetConfiguration()` in `src/inav_glue.c` | our default settings |
| `drivers/serial_tcp.c` | `src/ground_ports.c` | no lock shared with the flight thread, this computer only |
| `target/SITL/sim/*.c` | four empty functions in `src/ground_messages.c` | no simulator may feed the aircraft |

Replaced functions: see the `--wrap` list in `cmake/inav_hook.cmake`. Link-time optimization is off because of them.
