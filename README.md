# INAV run by AbstractX

INAV 9.1.1's own code flies; AbstractX runs it and brings the sensor packets. INAV's parts move to modern C++ one at a time, taking the better of INAV and Betaflight, each compared with the original.

**State (2026-12-27): flies in the simulator only. It has never run on the Cubie A7Z and must not be flown.**

| Part | Code | Checked by |
| :--- | :--- | :--- |
| Scheduler | C++, AbstractX | same flights with INAV's own scheduler |
| Sensor and motor connection | C and C++ | 13 flights, among them lost RC, GPS, compass and IMU |
| Gyro filters | C++, INAV's method and Betaflight's | bit for bit against both originals |
| Rate control, mixer, attitude, position, navigation, failsafe | INAV's C, unmodified | flights |
| E902 packets, motors on the A7Z | not started | |

## Start here
1. `docs/ARCHITECTURE.md`: the idea, and which processor does what.
2. `docs/SPECIFICATION.md`: the requirements of this program. The system's are in the `flight` repo, [SPEC-FLIGHT-15] to [SPEC-FLIGHT-21].
3. `docs/GYRO_FILTERS.md`: the first C++ part, as an example for the next ones.
4. `docs/INAV_ISSUES.md`: faults found in INAV. `docs/BETAFLIGHT_VS_INAV.md`: which features are worth taking.
5. `engineering_log.md`: what went wrong and why. `AGENTS.md`: rules for AI assistants.

## Build and test
```bash
# INAV and Betaflight at their pinned commits come with `repo sync` of the flight workspace, into external/
ABSTRACTX_PATH=<AbstractX checkout> ./build.sh
ctest --test-dir build -j3 --output-on-failure
```
