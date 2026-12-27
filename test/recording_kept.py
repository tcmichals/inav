#!/usr/bin/env python3
# @verifies [SPEC-IR-23] docs/SPECIFICATION.md
"""recording_kept.py <SITL.elf> <tcp base port>: a restart keeps the older recording; a recording that is impossible or refused is said."""
import os, pathlib, socket, subprocess, sys, tempfile, time
elf, port = sys.argv[1], sys.argv[2]
bad = 0
def check(ok, what, value=""):
    global bad
    bad += not ok
    print(f"  {'ok  ' if ok else 'FAIL'} {what} {value}")
with tempfile.TemporaryDirectory() as d:
    def run(to, seconds=4):
        env = dict(os.environ, INAV_TRACE=to); env.pop("INAV_SIM", None)
        p = subprocess.Popen([elf, f"--path={d}/e.bin", f"--tcpbaseport={port}"], env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        try: p.wait(seconds)
        except subprocess.TimeoutExpired: pass
        ended = p.poll(); p.kill()
        return ended, p.communicate()[0]
    file = pathlib.Path(d) / "x.ctf"
    run(str(file)); first = file.read_bytes()
    run(str(file)); second = file.read_bytes()
    kept = pathlib.Path(f"{file}.1")
    check(len(first) > 1000 and kept.exists() and kept.read_bytes() == first, "started again: the first recording is still there, bytes", len(first))
    check(len(second) > 1000 and second != first and pathlib.Path(f"{file}.1.names").exists(), "and a new one was made, bytes", len(second))
    ended, out = run("/nowhere/x.ctf")
    check(ended == 1 and "no recording possible" in out, "a file that can not be made: the program does not start", ended)
    ended, out = run("/dev/full")
    check(ended is None and out.count("refuses data") == 1, "storage that refuses data: said once, the program goes on", out.count("refuses data"))
sys.exit(bad != 0)
