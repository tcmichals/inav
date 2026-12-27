#!/bin/sh
# run_scenario.sh <SITL.elf> <scenario> <tcp base port>: one flight from fresh settings, in simulated time
d=$(mktemp -d) && trap 'rm -rf "$d"' EXIT
INAV_SIM=$2 "$1" --path="$d/eeprom.bin" --tcpbaseport="$3" 2>"$d/err" || { r=$?; tail -5 "$d/err"; exit $r; }
