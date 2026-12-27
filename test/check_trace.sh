#!/bin/sh
# @verifies [SPEC-IR-05] docs/SPECIFICATION.md
# check_trace.sh <SITL.elf> <AbstractX> <port>: a traced flight passes, and has an IMU-to-motor time for its motor commands (2 % may miss)
d=$(mktemp -d) && trap 'rm -rf "$d"' EXIT
here=$(dirname "$0")
INAV_TRACE="$d/t.ctf" "$here/run_scenario.sh" "$1" imu_loss "$3" > "$d/flight" || { cat "$d/flight"; echo "the flight failed"; exit 1; }
want=$(sed -n 's/.*motor commands \([0-9][0-9]*\).*/\1/p' "$d/flight")
python3 "$here/../tools/read_trace.py" "$d/t.ctf" "$2" > "$d/out" || { cat "$d/out"; echo "the trace can not be read"; exit 1; }
cat "$d/out"
got=$(sed -n 's/^IMU packet to motor command *\([0-9][0-9]*\).*/\1/p' "$d/out")
echo "motor commands: $want, in the trace: $got"
[ "${want:-0}" -gt 1000 ] && [ "${got:-0}" -ge $((want - want / 50)) ]
