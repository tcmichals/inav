# CLAUDE.md

The rules are in one file, shared by every AI tool. Change them there, not here.

@.agents/AGENTS.md

## Build & Test Commands

```bash
# From the tcmichals/flight workspace root (passes AbstractX in, builds and runs the tests)
cmake --workflow --preset sitl

# Or from this directory passing the AbstractX path
cmake -B build -DABSTRACTX_PATH=<path/to/AbstractX> && cmake --build build -j

# Run Submodule Differential Parity Tests (100% bit-exact against C sources)
./submodule_differential_test

# Run All 20 Unit Test Suites
./run_unit_tests

# Run Full-Stack 60-Second Flight Mission Parity
./full_stack_parity_test

# Run Coroutine Scheduler Benchmark
./scheduler_benchmark
```

For RP2350 Pico 2 bare-metal builds:
```bash
cmake -B build_pico2w -DPICO_BOARD=pico2_w -DBUILD_PICO2=ON -DABSTRACTX_PATH=<path/to/AbstractX>
cmake --build build_pico2w -j --target inav_abstractx_pico2w
```
