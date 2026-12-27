#!/usr/bin/env python3
# @verifies [SPEC-IR-17] docs/SPECIFICATION.md
"""realtime_refused.py <SITL.elf> <tcp base port>
Without the rights for a real-time priority, and with a wrong setting, the program says why and ends."""
import os, subprocess, sys, tempfile

elf, port = sys.argv[1:]
if os.geteuid() == 0: sys.exit(4)        # root is allowed to: nothing to refuse
for setting, reason in (("0:50", "priority: Operation not permitted"), ("0", "INAV_REALTIME must be"), ("0:0", "INAV_REALTIME must be")):
    with tempfile.TemporaryDirectory() as d:
        env = dict(os.environ, INAV_REALTIME=setting, INAV_TRACE=d + "/recording")
        env.pop("INAV_SIM", None)
        try:
            r = subprocess.run([elf, f"--path={d}/eeprom.bin", f"--tcpbaseport={port}"], env=env, capture_output=True, text=True, timeout=20)
        except subprocess.TimeoutExpired:
            sys.exit(f"FAILED: {setting}: the program runs without what was asked for")
        said = [l for l in r.stderr.splitlines() if "real-time" in l or "INAV_REALTIME" in l]
        print(setting, "->", r.returncode, said)
        if r.returncode != 1 or not any(reason in l for l in said): sys.exit("FAILED")
