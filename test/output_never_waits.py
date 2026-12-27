#!/usr/bin/env python3
# @verifies [SPEC-IR-30] docs/SPECIFICATION.md
"""output_never_waits.py <SITL.elf> <tcp base port>: the terminal stops reading, goes away, or the program restarts; it still answers"""
import os, pathlib, signal, socket, subprocess, sys, tempfile, time

elf, port, bad = sys.argv[1], int(sys.argv[2]), 0
REBOOT = 68

def check(ok, what, value=""):
    global bad
    bad += not ok
    print(f"  {'ok  ' if ok else 'FAIL'} {what} {value}", flush=True)

def answers(seconds=15):
    end = time.time() + seconds
    while time.time() < end:
        try:
            with socket.create_connection(("127.0.0.1", port), 1) as s:
                s.settimeout(3); s.sendall(b"$M<\x00\x65\x65")     # MSP_STATUS
                if s.recv(3) == b"$M>": return True
        except OSError: time.sleep(0.1)
    return False

def start(folder, out):
    return subprocess.Popen([elf, f"--path={folder}/eeprom.bin", f"--tcpbaseport={port}"], stdout=out, stderr=out, start_new_session=True, env={k: v for k, v in os.environ.items() if k != "INAV_SIM"})

def stop(p):
    try: os.killpg(p.pid, signal.SIGKILL)
    except ProcessLookupError: pass
    p.wait(); time.sleep(0.2)

def helpers(p): return subprocess.run(["pgrep", "-P", str(p.pid)], capture_output=True, text=True).stdout.split()

with tempfile.TemporaryDirectory() as d:
    r, w = os.pipe()
    os.set_blocking(w, False)
    try:
        while True: os.write(w, b"x" * 4096)
    except BlockingIOError: pass
    os.set_blocking(w, True)
    p = start(d, w)
    os.close(w)
    try:
        check(answers(), "nobody reads the terminal, and it is full: the program starts and answers")
        os.close(r)
        time.sleep(0.5)
        check(p.poll() is None and answers(), "the terminal is gone: still answers")
        os.kill(p.pid, signal.SIGHUP)                              # what Linux sends when an ssh connection breaks
        time.sleep(0.5)
        check(p.poll() is None and answers(), "told that its terminal hung up: still answers")
    finally: stop(p)

with tempfile.TemporaryDirectory() as d:
    log = pathlib.Path(d, "log")
    p = start(d, open(log, "w"))
    try:
        check(answers() and len(helpers(p)) == 1, "one process writes for it", len(helpers(p)))
        with socket.create_connection(("127.0.0.1", port), 5) as s:
            s.sendall(b"$M<\x00" + bytes([REBOOT, REBOOT]))
            end = time.time() + 15
            while "[SYSTEM] Reset" not in log.read_text() and time.time() < end: time.sleep(0.05)
        time.sleep(0.5)
        check(answers() and len(helpers(p)) == 1, "after a restart it is still the same single one", len(helpers(p)))
        check(log.read_text().count("[SETTINGS]") >= 2, "the restarted program writes to the same place")
    finally: stop(p)
    for _ in range(20):                                            # the last words before the end must not get lost
        e = subprocess.run([elf, f"--path={d}/eeprom.bin", f"--tcpbaseport={port}"], stdout=open(log, "w"), stderr=subprocess.STDOUT, env={**os.environ, "INAV_LISTEN": "nonsense"})
        if e.returncode == 0 or "INAV_LISTEN must be" not in log.read_text(): check(False, "the reason for ending is in the log"); break
    else: check(True, "20 refused starts: each time the reason is in the log")
sys.exit(bad != 0)
