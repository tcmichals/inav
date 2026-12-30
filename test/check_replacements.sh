#!/bin/sh
# @verifies [SPEC-IR-02] docs/SPECIFICATION.md
# INAV must call our functions, not its own. gpsFakeHandle is called through a table: fly_gps_loss shows that ours runs.
objdump -d -r "$1" > "${TMPDIR:-/tmp}/dis.$$" || exit 1
bad=0
for f in fakeGyroDetect fakeAccDetect fakeMagDetect lockMainPID writeMotors stopMotors gyroInit gyroFilter gyroUpdateDynamicLpf usleep mspFcProcessCommand cliEnter serialPassthrough systemReset compassUpdate isHardwareHealthy adcGetChannel calculateThrottleCompensationFactor blackboxWrite blackboxDeviceOpen config_streamer_impl_lock config_streamer_impl_unlock config_streamer_impl_write_word configFileSetPath clock_gettime; do
    ours=$(grep -cE "(call|bl|jmp|b)[a-z]* .*<__wrap_$f>" "${TMPDIR:-/tmp}/dis.$$")
    echo "$f: $ours calls to ours"
    theirs=$(awk -v f="<$f>" '/^[0-9a-f]+ </ { in_function = $2 } index($0, f) && $0 !~ /^[0-9a-f]+ </ && in_function !~ /^<__wrap_/ { print in_function }' "${TMPDIR:-/tmp}/dis.$$")
    [ -z "$theirs" ] || { echo "  INAV's own is called from $theirs"; bad=1; }
    [ "$ours" -gt 0 ] || { echo "  INAV does not call it"; bad=1; }
done
rm -f "${TMPDIR:-/tmp}/dis.$$"
exit $bad
