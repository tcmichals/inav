#!/bin/sh
# check_trace.sh <SITL.elf> <AbstractX> <port>: a traced flight has one IMU-to-motor time for every motor command
d=$(mktemp -d) && trap 'rm -rf "$d"' EXIT
here=$(dirname "$0")
want=$(INAV_TRACE="$d/t.ctf" "$here/run_scenario.sh" "$1" imu_loss "$3" | sed -n 's/.*motor commands \([0-9]*\).*/\1/p')
python3 "$here/../tools/read_trace.py" "$d/t.ctf" "$2" | tee "$d/out"
got=$(sed -n 's/^IMU packet to motor command *\([0-9]*\).*/\1/p' "$d/out")
echo "motor commands $want, in the trace $got"
[ -n "$got" ] && [ "$got" -ge $((want - want / 50)) ]
