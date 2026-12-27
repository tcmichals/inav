#!/usr/bin/env python3
# @verifies [SPEC-IR-14] docs/SPECIFICATION.md
"""aircraft_program.py <source folder> <AbstractX> <SITL.elf with the simulator> <tcp base port>
Builds the aircraft's program and looks for the simulator in it: in its symbols and texts, and by asking for a simulated flight."""
import os, pathlib, subprocess, sys, tempfile, time

source, abstractx, with_simulator, port = sys.argv[1:]
build = source + "/build-aircraft"
for command in (["cmake", "-S", source, "-B", build, f"-DABSTRACTX_PATH={abstractx}", "-DSIMULATOR=OFF"], ["cmake", "--build", build, "-j2"]):
    r = subprocess.run(command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    if r.returncode: sys.exit("FAILED to build:\n" + r.stdout[-2000:])
elf, bad = build + "/inav/bin/SITL.elf", 0

def check(ok, what):
    global bad
    bad += not ok
    print(f"  {'ok  ' if ok else 'FAIL'} {what}")

def traces(program):
    symbols = subprocess.run(["nm", "-C", program], capture_output=True, text=True, check=True).stdout
    texts = pathlib.Path(program).read_bytes()
    return [s for s in ("sim::World", "sim::g_world", "main_task", "sim_stall_us", "port_sim_") if s in symbols] + \
           [t for t in ("INAV_SIM_FAILSAFE_THROTTLE", "INAV_SIM_ALL_FILTERS", "climb_and_hold", "scenario %s") if t.encode() in texts]
symbols = subprocess.run(["nm", elf], capture_output=True, text=True, check=True).stdout
found = [s for s in ("exchangeDataWithXPlane", "soapWorker", "soapClientConnect") if s in symbols]
check(not found and "simXPlaneInit" in symbols, f"INAV's clients for X-Plane and RealFlight are not in it {found}")
for sim in ("xp", "rf"):
    r = subprocess.run([elf, f"--sim={sim}"], capture_output=True, text=True, timeout=10)
    check(r.returncode == 1 and "no connection to a simulator" in r.stdout + r.stderr, f"--sim={sim} is refused")
found = traces(with_simulator)
check(len(found) >= 5, f"the search works: finds the simulator in the test program {found}")
found = traces(elf)
check(not found, f"nothing of it in the aircraft's program {found}")
stubs = subprocess.run(["objdump", "-d", "--no-show-raw-insn", "--disassemble=sim_enabled", elf], capture_output=True, text=True, check=True).stdout
check("<sim_enabled>:" in stubs and "getenv" not in stubs, "sim_enabled and sim_on_flight_thread are the empty ones of no_simulator.cpp")
with tempfile.TemporaryDirectory() as d:
    p = subprocess.Popen([elf, f"--path={d}/e.bin", f"--tcpbaseport={port}"], env=dict(os.environ, INAV_SIM="hover"), stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    time.sleep(8)                                    # the simulated flight is over after 2 s
    running = p.poll() is None
    p.kill()
    out = p.communicate()[0]
check(running and "scenario" not in out and "armed" not in out, "INAV_SIM=hover starts no flight; the program runs on without sensors")
sys.exit(bad != 0)
