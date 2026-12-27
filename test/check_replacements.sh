#!/bin/sh
# INAV must call our drivers, not its built-in fake ones.
objdump -d -r "$1" > "${TMPDIR:-/tmp}/dis.$$" || exit 1
bad=0
for f in fakeGyroDetect fakeAccDetect fakeMagDetect lockMainPID writeMotors; do
    ours=$(grep -cE "(call|bl|jmp|b)[a-z]* .*<__wrap_$f>" "${TMPDIR:-/tmp}/dis.$$")
    echo "$f: $ours calls to ours"
    [ "$ours" -gt 0 ] || { echo "  INAV does not call it"; bad=1; }
done
rm -f "${TMPDIR:-/tmp}/dis.$$"
exit $bad
