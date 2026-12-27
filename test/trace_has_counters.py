#!/usr/bin/env python3
# @verifies [SPEC-IR-18] docs/SPECIFICATION.md
"""trace_has_counters.py <SITL.elf> <AbstractX> <tcp base port>
The packet counters in a recording are the ones the flight printed: with lost IMU packets, with unknown packets, and without faults."""
import os, pathlib, re, subprocess, sys, tempfile

elf, abstractx, port = sys.argv[1:]
reader = pathlib.Path(__file__).parent.parent / "tools/read_trace.py"
for n, scenario in enumerate(("hover", "imu_dropped", "bad_packets")):
    with tempfile.TemporaryDirectory() as d:
        env = dict(os.environ, INAV_SIM=scenario, INAV_TRACE=d + "/t.ctf")
        r = subprocess.run([elf, f"--path={d}/eeprom.bin", f"--tcpbaseport={int(port) + 2 * n}"], env=env, capture_output=True, text=True, timeout=60)
        said = re.search(r"imu (\d+) \(missing (\d+)\) compass (\d+) gps (\d+) rc (\d+) unknown (\d+), motor commands (\d+)", r.stdout)
        if r.returncode or not said: sys.exit(f"FAILED: the flight {scenario}\n{r.stdout[-600:]}")
        out = subprocess.run([sys.executable, reader, d + "/t.ctf", abstractx], capture_output=True, text=True).stdout
    got = {k: (int(e), int(x)) for k, e, x in re.findall(r"(\w+) (\d+) \(errors (\d+)\)", out)}
    imu, missing, compass, gps, rc, unknown, motors = map(int, said.groups())
    print(scenario, "flight:", said.group(0), "\n   recording:", got)
    if set(got) != {"IMU", "COMPASS", "GPS", "RC", "MOTORS", "REFUSED"}: sys.exit("FAILED: counters are missing in the recording")
    for name, want in (("IMU", imu), ("COMPASS", compass), ("GPS", gps), ("RC", rc), ("MOTORS", motors)):
        if got[name][0] != want: sys.exit(f"FAILED: {name}: {got[name][0]} in the recording, {want} in the flight")
    if got["IMU"][1] != missing or (missing > 0) != (scenario == "imu_dropped"): sys.exit("FAILED: missing IMU packets")
    if got["REFUSED"][1] < unknown or (unknown > 0) != (scenario == "bad_packets"): sys.exit("FAILED: refused packets")
