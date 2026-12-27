# Changes to INAV
Patches: none.

Left out of the build (INAV's files stay as they are):
| INAV file | Replaced by | Why |
| :--- | :--- | :--- |
| `scheduler/scheduler.c` | `src/scheduler_abx.c`, `src/abx_scheduler.cpp` | AbstractX decides what runs |
| `target/SITL/config.c` | `targetConfiguration()` in `src/inav_glue.c` | our default settings |

Replaced functions: see the `--wrap` list in `cmake/inav_hook.cmake`. Link-time optimization is off because of them.
