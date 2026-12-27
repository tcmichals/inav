#!/bin/sh
# Configure and build. ABSTRACTX_PATH: the AbstractX checkout. JOBS: compile jobs (default 3; this PC has little memory).
cd "$(dirname "$0")" || exit 1
[ -f build/CMakeCache.txt ] || cmake -S . -B build -DABSTRACTX_PATH="${ABSTRACTX_PATH:?set it to the AbstractX checkout}" || exit 1
cmake --build build -j"${JOBS:-3}"
