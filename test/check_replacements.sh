#!/bin/sh
# @verifies [SPEC-IR-02] docs/SPECIFICATION.md
# INAV must call our functions, not its own. gpsFakeHandle is called through a table: fly_gps_loss shows that ours runs.
objdump -d -r "$1" > "${TMPDIR:-/tmp}/dis.$$" || exit 1
bad=0
for f in fakeGyroDetect fakeAccDetect fakeMagDetect lockMainPID writeMotors gyroInit gyroFilter gyroUpdateDynamicLpf send usleep clock_gettime; do
    ours=$(grep -cE "(call|bl|jmp|b)[a-z]* .*<__wrap_$f>" "${TMPDIR:-/tmp}/dis.$$")
    echo "$f: $ours calls to ours"
    [ "$ours" -gt 0 ] || { echo "  INAV does not call it"; bad=1; }
done
rm -f "${TMPDIR:-/tmp}/dis.$$"
exit $bad
