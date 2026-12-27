# Instructions for AI assistants
Read `docs/SPECIFICATION.md`, then `../flight/docs/SPECIFICATION.md` [SPEC-FLIGHT-15] to [SPEC-FLIGHT-18].
- Never edit `external/inav`. A needed change is a patch in `patches/`, one subject each, listed in `patches/README.md`.
- A part moves to modern C++ only under [SPEC-FLIGHT-18]: whole part, same functions, compared with INAV's by running both. No `#ifdef` for features or boards in our code.
- Code taken from INAV or Betaflight gets an `@from` mark (`tools/upstream.py`).
- `external/betaflight` is for reading and for the unit tests only.
- A C++ part gets unit tests against the original C files, as in `test/unit` ([SPEC-IR-08]). Do not loosen a limit before the reason for the difference is known.
- Next C++ part, or a Betaflight feature: follow `.agents/skills/cpp-part/SKILL.md`. Before a commit: `.agents/skills/spec-change-review/SKILL.md`.
- A fault in INAV goes into `docs/INAV_ISSUES.md`. Send nothing to INAV without the owner.
- Build: `ABSTRACTX_PATH=<checkout> ./build.sh`. Test: `ctest --test-dir build -j3 --output-on-failure`.
- Expected values in tests come from the movement of the aircraft, not from what INAV printed.
- Simulator settings (`port_sim_settings`) are not settings for the aircraft.
- Lessons go in `engineering_log.md`. Say what was not checked.
