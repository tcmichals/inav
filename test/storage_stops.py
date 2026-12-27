#!/usr/bin/env python3
# @verifies [SPEC-IR-16] docs/SPECIFICATION.md
"""storage_stops.py <SITL.elf> <tcp base port>
A whole flight is recorded into a pipe that nobody reads: the worst storage there is. The flight must pass all the same."""
import os, subprocess, sys, tempfile

elf, port = sys.argv[1:]
with tempfile.TemporaryDirectory() as d:
    pipe = d + "/recording"
    os.mkfifo(pipe)
    reader = os.open(pipe, os.O_RDONLY | os.O_NONBLOCK)      # opened, so that the program can start; never read
    env = dict(os.environ, INAV_SIM="hover", INAV_TRACE=pipe)
    try:
        r = subprocess.run([elf, f"--path={d}/eeprom.bin", f"--tcpbaseport={port}"], env=env, capture_output=True, text=True, timeout=60)
    except subprocess.TimeoutExpired:
        sys.exit("FAILED: the flight program waits for the storage")
    os.close(reader)
    print(r.stdout[-600:])
    if r.returncode or "hover: passed" not in r.stdout: sys.exit("FAILED: the flight")
    if "not all of it could be written" not in r.stdout: sys.exit("FAILED: the storage did not stop, or the loss was not said")
