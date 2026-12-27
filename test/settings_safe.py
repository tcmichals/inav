#!/usr/bin/env python3
# @verifies [SPEC-IR-26] docs/SPECIFICATION.md
"""settings_safe.py <SITL.elf> <tcp base port>
The settings file while the storage is slow, fails, or the program is killed; and a damaged file at the start. Needs strace."""
import os, pathlib, re, shutil, signal, socket, struct, subprocess, sys, tempfile, time

elf, port = sys.argv[1], int(sys.argv[2])
if not shutil.which("strace"): print("no strace"); sys.exit(4)
SETTING, SET_SETTING, SAVE, REBOOT = 0x1003, 0x1004, 250, 68
NAME, bad = b"mc_p_pitch\0", 0

def check(ok, what, value=""):
    global bad
    bad += not ok
    print(f"  {'ok  ' if ok else 'FAIL'} {what} {value}", flush=True)

def crc8(data):
    c = 0
    for b in data:
        c ^= b
        for _ in range(8): c = (c << 1 ^ 0xD5 if c & 0x80 else c << 1) & 0xFF
    return c

class Program:
    def __init__(self, folder, *strace):
        self.d, self.file = folder, pathlib.Path(folder, "eeprom.bin")
        self.log = pathlib.Path(folder, "log")
        tracer = ["strace", "-f", "-o", f"{folder}/trace", *strace] if strace else []
        self.p = subprocess.Popen([*tracer, elf, f"--path={self.file}", f"--tcpbaseport={port}"], stdout=open(self.log, "w"), stderr=subprocess.STDOUT, start_new_session=True)
        self.connect()
    def connect(self):
        for _ in range(150):
            try: self.s = socket.create_connection(("127.0.0.1", port), 8); return
            except OSError: time.sleep(0.1)
        sys.exit("no connection: " + self.log.read_text()[-400:])
    def ask(self, command, data=b""):
        body = struct.pack("<BHH", 0, command, len(data)) + data
        self.s.sendall(b"$X<" + body + bytes([crc8(body)]))
        got = b""
        while len(got) < 8 or len(got) < 9 + struct.unpack_from("<H", got, 6)[0]:
            part = self.s.recv(4096)
            if not part: sys.exit("connection closed")
            got += part
        if got[:3] != b"$X>": sys.exit(f"command {command} refused")
        return got[8:-1]
    def value(self): return int.from_bytes(self.ask(SETTING, NAME), "little")
    def save(self, v): self.ask(SET_SETTING, NAME + v.to_bytes(len(self.ask(SETTING, NAME)), "little")); self.ask(SAVE)
    def wait_saved(self, value=None):                    # until the file is there and nothing more is written
        if value is not None: self.save(value)
        before = -1
        for _ in range(40):
            now = self.log.read_text().count("[SETTINGS] saved")
            if now and now == before: return
            before = now
            time.sleep(0.3)
        sys.exit("never saved: " + self.log.read_text()[-400:])
    def kill(self):
        self.s.close()
        try: os.killpg(self.p.pid, signal.SIGKILL)
        except ProcessLookupError: pass
        self.p.wait(); time.sleep(0.2)

def flight(name, body, *strace, prepare=None):
    print(name)
    with tempfile.TemporaryDirectory() as d:
        if prepare: prepare(pathlib.Path(d))
        p = Program(d, *strace)
        try: body(p)
        finally: p.kill()

def order(p):
    p.wait_saved(); p.wait_saved(61); p.wait_saved(62)
    main, steps, others = None, [], []
    for line in open(f"{p.d}/trace"):
        thread, call = line.split(None, 1)
        main = main or thread
        if call.startswith("open") and "eeprom" in call and "O_WRONLY" not in call and "O_RDWR" not in call: continue
        if "eeprom" in call and call.startswith(("open", "rename", "write")) and "[" not in call or re.match(r"(fsync|<... fsync)", call): steps.append((thread, call.strip()))
    check(all(t != main for t, _ in steps), "the flight thread neither writes, renames nor waits for the storage")
    kinds = []
    for _, c in steps:
        k = "new" if c.startswith("open") and ".new" in c else "rename" if c.startswith("rename") else "fsync" if "fsync" in c and "unfinished" not in c else None
        if c.startswith("open") and ".new" not in c: k = "WRITES THE FILE IN PLACE"
        if k: kinds.append(k)
    check(len(kinds) >= 12 and kinds == ["new", "fsync", "rename", "fsync"] * (len(kinds) // 4), "each time: new file, on the storage, renamed, name on the storage", "" if kinds[:4] == ["new", "fsync", "rename", "fsync"] else kinds)

def slow(p):
    p.value()                                        # the first answer after a start takes 1.4 s, with or without saving
    t = time.time(); p.save(63); p.save(64); worst = time.time() - t
    for _ in range(50):
        t = time.time(); p.value(); worst = max(worst, time.time() - t); time.sleep(0.02)
    check(worst < 0.5, "the storage takes 2 s for each step: longest wait for an answer, s", f"{worst:.3f}")
    check("[SETTINGS] saved" not in p.log.read_text(), "it was still being written then")
    p.s.sendall(b"$M<\x00" + bytes([REBOOT, REBOOT]))
    p.s.settimeout(15)
    while "[SYSTEM] Reset" not in p.log.read_text() and time.time() < t + 20: time.sleep(0.05)
    time.sleep(0.5); p.s.close(); p.connect()
    check(p.value() == 64, "restart ordered right after saving: the last value is there", p.value())

def refused(p):
    p.save(65); time.sleep(0.5)
    check("NOT SAVED" in p.log.read_text(), "the storage refuses: said")
    check(p.p.poll() is None and p.value() == 65, "still running with the new value")
    check(not p.file.exists(), "no half file under the real name")

def killed(p):
    p.wait_saved(); wrong = 0
    for i in range(12):
        for v in range(4): p.save(40 + (i * 4 + v) % 50)
        time.sleep(0.0007 * i)
        p.kill()
        p.__init__(p.d)
        wrong += "[SETTINGS] loaded" not in p.log.read_text() or not 40 <= p.value() < 90
    check(wrong == 0, "killed 12 times while saving: starts without a good file", wrong)

good = {}
def keep(p): p.wait_saved(); p.wait_saved(77); good["file"] = p.file.read_bytes()
def damaged(content):
    def body(p):
        aside = pathlib.Path(str(p.file) + ".unusable")
        check(aside.exists() and aside.read_bytes() == content, "kept under another name, unchanged")
        p.wait_saved()
        check(p.value() != 77, "INAV's defaults", p.value())
    return body

flight("order of the steps", order, "-e", "trace=openat,open,write,rename,renameat,renameat2,fsync,fdatasync")
flight("slow storage", slow, "-e", "trace=fsync", "-e", "inject=fsync:delay_enter=2000000:when=1..2")
flight("storage refuses", refused, "-e", "trace=fsync", "-e", "inject=fsync:error=EIO")
flight("killed", killed)
flight("a good file", keep)
g = good["file"]
for name, content in {"cut off": g[:300], "empty": b"", "one bit wrong": g[:200] + bytes([g[200] ^ 1]) + g[201:], "too long": g + b"x"}.items():
    flight("damaged file: " + name, damaged(content), prepare=lambda d: (d / "eeprom.bin").write_bytes(content))
sys.exit(bad != 0)
