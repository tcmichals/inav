#!/usr/bin/env python3
# @verifies [SPEC-IR-28] docs/SPECIFICATION.md
"""ports_closed.py <SITL.elf> <tcp base port>: which addresses the flight program listens on. The kernel's own list is read (/proc/net/tcp*)."""
import os, socket, subprocess, sys, tempfile, time
elf, base = sys.argv[1], int(sys.argv[2])
bad = 0
def check(ok, what, value=""):
    global bad
    bad += not ok
    print(f"  {'ok  ' if ok else 'FAIL'} {what} {value}")
def listening(ports):
    found = set()
    for name in ("tcp", "tcp6"):
        for line in open("/proc/net/" + name).readlines()[1:]:
            address, port = line.split()[1].split(":")
            if line.split()[3] != "0A" or int(port, 16) not in ports: continue
            raw = b"".join(bytes.fromhex(address[i:i + 8])[::-1] for i in range(0, len(address), 8))
            text = socket.inet_ntop(socket.AF_INET if len(raw) == 4 else socket.AF_INET6, raw)
            found.add((text.replace("::ffff:", ""), int(port, 16)))
    return found
def run(port, listen):
    env = dict(os.environ); env.pop("INAV_LISTEN", None); env.pop("INAV_SIM", None)
    if listen is not None: env["INAV_LISTEN"] = listen
    with tempfile.TemporaryDirectory() as d:
        p = subprocess.Popen([elf, f"--path={d}/e.bin", f"--tcpbaseport={port}"], env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        for _ in range(50):
            if p.poll() is not None or listening(range(port, port + 8)): break
            time.sleep(0.1)
        time.sleep(0.5)
        found, ended = listening(range(port, port + 8)), p.poll()
        reached = {}
        for host in ("127.0.0.1", "127.0.0.2"):          # the second one stands for any other address of this computer
            try: socket.create_connection((host, port), 1).close(); reached[host] = True
            except OSError: reached[host] = False
        p.kill()
        return found, ended, reached, p.communicate()[0]
found, ended, reached, _ = run(base, None)
check(found and {a for a, _ in found} == {"127.0.0.1"}, "without a setting: only this computer", sorted(found))
check(reached == {"127.0.0.1": True, "127.0.0.2": False}, "connections", reached)
found, ended, reached, _ = run(base + 10, "127.0.0.2")
check(found and {a for a, _ in found} == {"127.0.0.2"} and reached == {"127.0.0.1": False, "127.0.0.2": True}, "INAV_LISTEN=127.0.0.2: only that address", sorted(found))
for text in ("everyone", ""):
    found, ended, reached, out = run(base + 20, text)
    check(ended == 1 and not found and "INAV_LISTEN must be" in out, f"INAV_LISTEN={text!r}: refused, the program ends", ended)
sys.exit(bad != 0)
