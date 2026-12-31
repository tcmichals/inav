# SPDX-License-Identifier: GPL-3.0-or-later
# @impl [SPEC-IR-38] docs/SPECIFICATION.md: asks the flight program and its computer; changes nothing
"""What Studio's live view shows, without a screen. `Live(place)` keeps asking in the background until stop()."""
import collections, ctypes, importlib, os, pathlib, re, select, shlex, socket, struct, subprocess, sys, tempfile, threading, time

ROOT = pathlib.Path(__file__).resolve().parent.parent
ABSTRACTX = pathlib.Path(os.environ.get("ABSTRACTX_PATH", ROOT.parent / "AbstractX"))
for folder in (ROOT / "checkout", ABSTRACTX / "tools/visualizer"):
    if str(folder) not in sys.path: sys.path.append(str(folder))
from checkout_steps import IMU_TO_MOTOR, PID_TASK, TASK, crc8
event_streams, runtime_stats = (importlib.import_module(m) for m in ("event_streams", "runtime_stats"))

OLD = 1.0            # s: older values are shown as old
KEEP = 60            # s of history for the curves

# fc/runtime_config.h of the pinned INAV; the test compares the bits
NOT_ARMING = {6: "no-fly zone", 7: "failsafe is active", 8: "not level", 9: "sensors are calibrating", 10: "CPU overloaded", 11: "navigation not safe (GPS, home, or a navigation switch is on)",
              12: "compass not calibrated", 13: "accelerometer not calibrated", 14: "arm switch was on already: switch it off first", 15: "a sensor is missing or faulty",
              16: "failsafe switch is on", 18: "no RC signal", 19: "throttle is not at the bottom", 20: "INAV's console is open", 21: "menu is open", 22: "OSD menu is open",
              23: "roll or pitch stick not in the middle", 24: "servo trim is on", 25: "out of memory", 26: "a setting is not allowed (also: INAV_REALTIME not set)",
              27: "motor output error", 28: "pre-arm switch is off", 29: "motors are beeping", 30: "just landed: switch arm off first"}
ARMED = 1 << 2
SENSORS = {0: "accelerometer", 1: "barometer", 2: "compass", 3: "GPS", 4: "rangefinder", 5: "optical flow", 6: "airspeed", 15: "hardware fault"}


def s16(d): return struct.unpack(f"<{len(d) // 2}h", d[:len(d) // 2 * 2])
def u16(d): return struct.unpack(f"<{len(d) // 2}H", d[:len(d) // 2 * 2])

def attitude(d):
    roll, pitch, yaw = s16(d[:6])
    return {"roll": roll / 10, "pitch": pitch / 10, "heading": yaw}       # pitch: nose down is positive, as INAV has it

def status(d):
    step_us, _, sensors, load, _, flags = struct.unpack_from("<HHHHBI", d)
    return {"step_us": step_us, "load": load, "flags": flags, "armed": bool(flags & ARMED), "why_not": [t for b, t in NOT_ARMING.items() if flags >> b & 1],
            "sensors": [t for b, t in SENSORS.items() if sensors >> b & 1], "boxes": int.from_bytes(d[13:-1], "little")}

def altitude(d):
    height, climb = struct.unpack_from("<ih", d)
    return {"height": height / 100, "climb": climb / 100}

def imu(d):
    v = s16(d[:18])
    return {"acc_g": [x / 512 for x in v[:3]], "gyro_dps": v[3:6], "mag": v[6:9]}

def gps(d):
    fix, sats, lat, lon, height, speed, course, hdop = struct.unpack_from("<BBiihHHH", d)
    return {"fix": ("no fix", "2D", "3D")[fix] if fix < 3 else str(fix), "sats": sats, "lat": lat / 1e7, "lon": lon / 1e7, "height": height, "speed": speed / 100, "course": course / 10, "hdop": hdop / 100}

def battery(d):
    _, volt, amp, _, mah = struct.unpack_from("<BHhII", d)
    return {"volt": volt / 100, "amp": amp / 100, "mah": mah}

# Every message this program can send. Each one is a question; INAV's code for it changes nothing.
QUESTIONS = {"attitude": (108, attitude), "status": (0x2000, status), "motors": (104, lambda d: u16(d)[:4]), "sticks": (105, lambda d: u16(d)), "altitude": (109, altitude),
             "imu": (102, imu), "gps": (106, gps), "battery": (0x2002, battery), "variant": (2, lambda d: d.decode("ascii", "replace")), "version": (3, lambda d: ".".join(map(str, d))),
             "box_names": (116, lambda d: d.decode("ascii", "replace").rstrip(";").split(";"))}
FAST, SLOW, ONCE = ("attitude", "status", "motors", "sticks", "altitude"), ("imu", "gps", "battery"), ("variant", "version", "box_names")
NAME = {number: name for name, (number, _) in QUESTIONS.items()}


def question(name):
    body = struct.pack("<BHH", 0, QUESTIONS[name][0], 0)
    return b"$X<" + body + bytes([crc8(body)])


def take_answers(buffer):
    """Removes whole answers from the front: [(name, value or None if INAV refused or the bytes make no sense)]."""
    got = []
    while (at := buffer.find(b"$X")) >= 0:
        del buffer[:at]
        if len(buffer) < 8: break
        number, size = struct.unpack_from("<HH", buffer, 4)
        if size > 2048: del buffer[:2]; continue                           # no answer is that long: not a start
        if len(buffer) < 9 + size: break
        frame = bytes(buffer[:9 + size])
        if crc8(frame[3:-1]) != frame[-1]: del buffer[:2]; continue        # not a message: look for the next start
        del buffer[:9 + size]
        if number not in NAME: continue
        value = None
        if frame[2:3] == b">":
            try: value = QUESTIONS[NAME[number]][1](frame[8:-1])
            except (struct.error, ValueError, IndexError): pass
        got.append((NAME[number], value))
    return got


# Read once a second on the computer that flies. Two greps and a tail; ends by itself when the connection is gone.
HEALTH = ("cd /sys/class && while :; do grep -s . thermal/thermal_zone*/type thermal/thermal_zone*/temp /sys/devices/system/cpu/cpu*/cpufreq/scaling_cur_freq "
          "remoteproc/remoteproc0/state remoteproc/remoteproc0/firmware; grep -s ^cpu /proc/stat; tail -n 12 /sys/kernel/debug/remoteproc/remoteproc0/trace0 2>/dev/null | sed 's/^/E902:/'; "
          "echo; echo @end || exit; sleep 1; done")


def read_health(lines, before):
    """One round of HEALTH -> values, and the CPU counters for the next round."""
    at = lambda pattern: {m[1]: m[2].strip() for l in lines if (m := re.match(pattern, l))}
    kinds, temps = at(r"thermal/thermal_zone(\d+)/type:(.*)"), at(r"thermal/thermal_zone(\d+)/temp:(-?\d+)")
    cpu = {}
    for l in lines:
        if m := re.match(r"cpu(\d+) +([\d ]+)", l):
            n = [int(x) for x in m[2].split()]
            cpu[int(m[1])] = (sum(n[:8]), n[3] + n[4])                    # all, idle and waiting for storage
    load = {c: 100 * (1 - (idle - before[c][1]) / (total - before[c][0])) for c, (total, idle) in cpu.items() if c in before and total > before[c][0]}
    return {"temps": {f"{kinds.get(z, 'sensor')} ({z})": int(t) / 1000 for z, t in sorted(temps.items(), key=lambda x: int(x[0]))},
            "load": load, "mhz": {int(c): int(k) / 1000 for c, k in at(r"/sys/devices/system/cpu/cpu(\d+)/cpufreq/scaling_cur_freq:(\d+)").items()},
            "e902": at(r"remoteproc/remoteproc0/(state|firmware):(.*)"), "e902_report": [l[5:].rstrip() for l in lines if l.startswith("E902:")]}, cpu


def ends_with_us():
    """In the new process: Linux ends it when Studio is gone, also after a crash or a kill."""
    ctypes.CDLL(None).prctl(1, 9)                                           # PR_SET_PDEATHSIG, SIGKILL


def free_port():
    with socket.create_server(("127.0.0.1", 0)) as s: return s.getsockname()[1]


class SimulatedFlight:
    """INAV with the simulated aircraft, on this PC and in real time. Starts again when the flight is over."""
    simulated = True
    trace_from = ("127.0.0.1",)

    def __init__(self, scenario="rth", elf=ROOT / "build/inav/bin/SITL.elf"):
        self.scenario, self.elf, self.process, self.folder, self.result = scenario, pathlib.Path(elf), None, None, ""
        self.name = f"SIMULATED FLIGHT '{scenario}' on this PC"
        self.port, self.trace_port, self.health = free_port(), None, None

    def start(self):
        """Called again and again: starts what is not running."""
        if not self.elf.exists(): raise FileNotFoundError(f"{self.elf} is missing: run build.sh first")
        if self.health is None or self.health.poll() is not None:
            self.health = subprocess.Popen(["sh", "-c", HEALTH], stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
        if self.process and self.process.poll() is None: return
        if self.process:
            self.result = f"last flight: {'passed' if self.process.returncode == 0 else f'ended with {self.process.returncode}'}"
        self.folder = self.folder or tempfile.TemporaryDirectory()
        env = {k: v for k, v in os.environ.items() if not k.startswith("INAV_")}
        env |= {"INAV_SIM": self.scenario, "INAV_SIM_REALTIME": "1", "INAV_TRACE": f"udp:127.0.0.1:{self.trace_port}"}
        with open(self.folder.name + "/log", "w") as log:
            self.process = subprocess.Popen([self.elf, f"--path={self.folder.name}/eeprom.bin", f"--tcpbaseport={self.port}"], env=env, stdout=log, stderr=log, preexec_fn=ends_with_us)

    def stop(self):
        for p in (self.process, self.health):
            if p and p.poll() is None: p.kill()
            if p: p.wait()
        self.process = self.health = None
        if self.folder: self.folder.cleanup(); self.folder = None

    def hint(self): return self.result


class Board:
    """A flight program that somebody started on the board, seen through one ssh connection."""
    simulated = False

    def __init__(self, target, inav_port=5760, ssh=("ssh",)):
        if not re.fullmatch(r"([\w.]+@)?\w[\w.\-]*", target): raise ValueError("give the board as user@address")
        self.target, self.inav_port, self.ssh = target, inav_port, list(ssh)
        self.name, self.port, self.trace_port, self.health, self.errors = f"BOARD {target}", free_port(), None, None, None
        self.trace_from = ()

    def start(self):
        if self.health and self.health.poll() is None: return
        why = self.stop()
        if why: raise ConnectionError(why)
        if not self.trace_from:
            said = subprocess.run([*self.ssh, "-G", self.target], capture_output=True, text=True).stdout
            host = m[1] if (m := re.search(r"^hostname (.+)$", said, re.M)) else self.target.split("@")[-1]
            self.trace_from = tuple({a[4][0] for a in socket.getaddrinfo(host, None, socket.AF_INET)})
        self.errors = tempfile.TemporaryFile("w+")
        self.health = subprocess.Popen([*self.ssh, "-o", "BatchMode=yes", "-o", "ConnectTimeout=5", "-o", "ServerAliveInterval=2", "-o", "ServerAliveCountMax=2", "-o", "ExitOnForwardFailure=yes",
                                        "-L", f"127.0.0.1:{self.port}:127.0.0.1:{self.inav_port}", self.target, HEALTH], stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=self.errors)

    def stop(self):
        """Returns what ssh said when it had ended by itself."""
        said = ""
        if self.health:
            if self.health.poll() is None: self.health.kill()
            else:
                self.errors.seek(0)
                said = next((l for l in reversed(self.errors.read().splitlines()) if l.strip()), "") or f"ssh ended with {self.health.returncode}"
            self.health.wait()
        self.health = None
        return said

    def hint(self):
        """The setting that sends the profiler stream here."""
        if not self.trace_from: return ""
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.connect((self.trace_from[0], 9))                              # sends nothing; Linux picks the address
            return f"For times and packet counts start INAV with INAV_TRACE=udp:{s.getsockname()[0]}:{self.trace_port}"


class Live:
    def __init__(self, place, trace_port=0):
        self.place, self.running, self.values, self.error = place, True, {}, {"computer": "", "INAV": ""}
        self.curves = {n: collections.deque() for n in ("roll", "pitch", "height", "imu_to_motor_us", "gap_us", "hottest")}
        self.connected = False
        self.lost_in_program = self.refused_senders = 0
        self.udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.udp.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4 << 20)
        self.udp.bind(("127.0.0.1" if place.simulated else "0.0.0.0", trace_port))
        place.trace_port = self.udp.getsockname()[1]
        self.threads = [threading.Thread(target=f, daemon=True) for f in (self._computer, self._inav, self._trace)]
        for t in self.threads: t.start()

    def stop(self):
        self.running = False
        for t in self.threads: t.join(5)
        self.place.stop(); self.udp.close()

    def get(self, name):
        """(value, is old); (None, True) if it never came."""
        at, value = self.values.get(name, (0, None))
        return value, value is None or time.monotonic() - at > (OLD if name != "computer" else 3)

    def _put(self, name, value):
        if value is not None: self.values[name] = (time.monotonic(), value)

    def _curve(self, name, value):
        c, now = self.curves[name], time.monotonic()
        c.append((now, value))
        while c and c[0][0] < now - KEEP: c.popleft()

    def _wait(self, seconds):
        end = time.monotonic() + seconds
        while self.running and time.monotonic() < end: time.sleep(0.05)

    def _computer(self):
        """Keeps the connection (or the simulated flight) up and reads the computer's health."""
        lines, cpu, rest, source = [], {}, b"", None
        while self.running:
            try:
                self.place.start()
                if source is not self.place.health: source, rest, lines, cpu = self.place.health, b"", [], {}
                if not select.select([source.stdout], [], [], 0.2)[0]: continue
                part = os.read(source.stdout.fileno(), 65536)
                if not part: source.wait(2); continue                       # ended: start() says why
                *whole, rest = (rest + part).split(b"\n")
                for l in whole:
                    if l.strip() != b"@end": lines.append(l.decode("utf-8", "replace")); continue
                    value, cpu = read_health(lines, cpu)
                    lines = []
                    self._put("computer", value); self.error["computer"] = ""
                    if value["temps"]: self._curve("hottest", max(value["temps"].values()))
            except Exception as e:
                self.error["computer"] = f"{e}" or type(e).__name__
                self._wait(2)

    def _inav(self):
        while self.running:
            try:
                with socket.create_connection(("127.0.0.1", self.place.port), 2) as s:
                    self._ask(s)
            except OSError as e: self.error["INAV"] = "nothing answers: INAV is not running there" if isinstance(e, (ConnectionRefusedError, ConnectionResetError)) else str(e)
            self.connected = False
            self._wait(0.5)

    def _ask(self, s):
        s.settimeout(2)
        known, turn = False, 0
        while self.running:
            began = time.monotonic()
            names = FAST + (SLOW if turn % 4 == 0 else ()) + (() if known else ONCE)
            s.sendall(b"".join(map(question, names)))
            waiting, buffer = set(names), bytearray()
            while waiting:
                try: part = s.recv(4096)
                except TimeoutError: raise ConnectionError("connected, but INAV does not answer") from None
                if not part: raise ConnectionResetError("closed")
                buffer += part
                for name, value in take_answers(buffer):
                    waiting.discard(name); self._put(name, value)
                    if name == "attitude" and value:
                        for axis in ("roll", "pitch"): self._curve(axis, value[axis])
                    if name == "altitude" and value: self._curve("height", value["height"])
            known, self.connected, self.error["INAV"] = True, True, ""
            turn += 1
            time.sleep(max(0, 0.05 - (time.monotonic() - began)))

    def _trace(self):
        """AbstractX's profiler stream: control steps, IMU packet to motor command, packet counters."""
        self.udp.settimeout(0.2)
        steps, last, times, gaps, since, before = 0, None, [], [], time.monotonic(), None
        while self.running:
            try: packet, sender = self.udp.recvfrom(65536)
            except TimeoutError: packet = None
            if packet and sender[0] not in self.place.trace_from: self.refused_senders += 1; packet = None
            if packet and (t := event_streams.decode_timeline(packet)):
                self.lost_in_program = t["dropped"]
                us = 1e6 / t["cycle_hz"]
                for span in t["spans"]:
                    if span["id"] == TASK + PID_TASK:
                        if last is not None and 0 < span["start"] - last < 10 * t["cycle_hz"]: gaps.append((span["start"] - last) * us)
                        last, steps = span["start"], steps + 1
                    elif span["id"] == IMU_TO_MOTOR: times.append(span["duration"] * us)
            elif packet and (r := runtime_stats.decode(packet)):
                rows = {d["name"]: d for d in r["drivers"]}
                rates = {d["name"]: d["irq_per_s"] for d in (runtime_stats.rates(before, r) or {"drivers": []})["drivers"]} if before else {}
                self._put("packets", {n: {"count": d["events"], "missing": d["errors"], "per_s": rates.get(n)} for n, d in rows.items()})
                before = r
            now = time.monotonic()
            if now - since >= 1:
                if steps:
                    times.sort(); gaps.sort()
                    self._put("times", {"steps_per_s": steps / (now - since), "typical_us": times[len(times) // 2] if times else None, "worst_us": times[-1] if times else None,
                                        "longest_gap_us": gaps[-1] if gaps else None})
                    if times: self._curve("imu_to_motor_us", times[-1])
                    if gaps: self._curve("gap_us", gaps[-1])
                steps, times, gaps, since = 0, [], [], now
