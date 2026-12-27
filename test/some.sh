#!/bin/bash
# some.sh <scenario>...: fly these, three at a time, logs in build/<scenario>.log
cd "$(dirname "$0")/.." || exit 1
p=22000
for s in "$@"; do
  while [ "$(jobs -rp | wc -l)" -ge 3 ]; do wait -n; done
  p=$((p + 10)); (timeout 60 test/run_scenario.sh build/inav/bin/SITL.elf "$s" $p > "build/$s.log" 2>&1; echo "== $s exit $?" >> "build/$s.log") &
done
wait
for s in "$@"; do grep -vE 'EEPROM|GIMBAL|SYSTEM|SIM\]' "build/$s.log"; done
