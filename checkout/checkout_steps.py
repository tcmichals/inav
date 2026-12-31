# SPDX-License-Identifier: GPL-3.0-or-later
# @impl [SPEC-IR-19] [SPEC-IR-39] docs/SPECIFICATION.md: the first steps and the links, against the simulator on the PC
"""The flight program on this PC, and the steps that judge it. A board is not supported yet, so every result here is a simulator result."""
import contextlib, hashlib, importlib.util, io, os, pathlib, re, socket, struct, subprocess, sys, tempfile, threading, time, types
from checkout_engine import NotPossible, SIMULATOR, Step

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))
import link_report
ABSTRACTX = pathlib.Path(os.environ.get("ABSTRACTX_PATH", ROOT.parent / "AbstractX"))
MSP_FC_VARIANT, MSP_FC_VERSION, MSP_BUILD_INFO = 2, 3, 5
PID_TASK, TASK, IMU_TO_MOTOR = 1, 0xA0000000, 0xB0000001      # src/profile.hpp


def read_recording(packets):
    """The numbers tools/read_trace.py finds, and every status report."""
    with tempfile.NamedTemporaryFile(suffix=".ctf") as f:
        f.write(b"".join(packets)); f.flush()
        spec = importlib.util.spec_from_file_location("read_trace", ROOT / "tools/read_trace.py")     # a script: it reads sys.argv, prints and exits
        reader = importlib.util.module_from_spec(spec)
        before, path = sys.argv, list(sys.path)
        sys.argv = ["read_trace.py", f.name, str(ABSTRACTX)]
        try:
            with contextlib.redirect_stdout(io.StringIO()), contextlib.suppress(SystemExit): spec.loader.exec_module(reader)
        finally: sys.argv, sys.path[:] = before, path
    reports = [r for p in packets if (r := reader.runtime_stats.decode(p))]
    links = [r for p in packets if (r := link_report.decode(p))]          # each is the whole count so far: the last one counts
    return types.SimpleNamespace(packets=len(packets), spans=reader.spans, dropped=reader.dropped, unreadable=reader.bad, reports=reports, links=links, not_taken=0, said="")


class LocalProgram:
    """Starts the flight program on this PC: on the ground on the real clock, or in a simulated flight."""
    place = SIMULATOR          # not a setting: nothing started by this class can be a board
    receive_buffer = 8 << 20

    def __init__(self, elf, tcp_port=25000, udp_port=25300, scenario="hover"):
        self.elf, self.tcp_port, self.udp_port, self.scenario = pathlib.Path(elf), tcp_port, udp_port, scenario
        self.process, self.kept = None, {}

    def forget(self):
        """The next step flies again."""
        self.kept = {}

    def about(self):
        return {"file": self.elf.name, "sha256": hashlib.sha256(self.elf.read_bytes()).hexdigest(), "simulated_flight": self.scenario}

    def stop(self):
        if self.process and self.process.poll() is None: self.process.kill()
        if self.process: self.process.wait()

    @contextlib.contextmanager
    def started(self, **settings):
        env = {k: v for k, v in os.environ.items() if not k.startswith("INAV_")}
        with tempfile.TemporaryDirectory() as d, open(d + "/log", "w+") as log:
            self.process = subprocess.Popen([self.elf, f"--path={d}/eeprom.bin", f"--tcpbaseport={self.tcp_port}"], env=env | settings, stdout=log, stderr=log)
            try: yield log
            finally: self.stop()

    def connect(self):
        for _ in range(50):
            try: return socket.create_connection(("127.0.0.1", self.tcp_port), 2)
            except OSError: time.sleep(0.1)
        raise ConnectionError(f"nothing accepts a connection on TCP port {self.tcp_port}")

    def ask(self, commands):
        """MSP version 2: the answer to each command."""
        with self.started(), self.connect() as s:
            return [msp(s, c) for c in commands]

    def tasks_switched_on(self):
        """{number: name} from INAV's own command line. It has to be started again after that, so this comes from a start of its own."""
        with self.started(), self.connect() as s:
            s.sendall(b"#"); until(s, b"\r\n# ")
            s.sendall(b"tasks\r\n")
            text = until(s, b"\r\n# ").decode("ascii", "replace")
        return {int(n): name for n, name in re.findall(r"^\s*(\d+) -\s+(\S+)\s", text, re.M)}

    def recording(self, scenario=None, board=False):
        """The profiler stream of one whole simulated flight. board: through the E902's program and the shared memory, as on the aircraft."""
        key = (scenario or self.scenario, board)
        if key in self.kept: return self.kept[key]
        packets = []
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, self.receive_buffer)
            s.bind(("127.0.0.1", self.udp_port)); s.settimeout(0.5)
            with self.started(**self.stream(key[0]), **({"INAV_SIM_BOARD": "1"} if board else {})) as log:
                while True:
                    try: packets.append(s.recv(65536))
                    except TimeoutError:
                        if self.process.poll() is not None: break
                log.seek(0); said = log.read()
            not_taken = lost_by_linux(s)
        if self.process.returncode:
            raise RuntimeError(f"the simulated flight {key[0]} ended with {self.process.returncode} " + " ".join(re.findall(r"FAIL.*|unknown scenario", said)))
        if not packets: raise ConnectionError(f"no packet of the profiler stream arrived on UDP port {self.udp_port}")
        kept = self.kept[key] = read_recording(packets)
        kept.not_taken, kept.said = not_taken, said
        return kept

    def stream(self, scenario):
        return {"INAV_SIM": scenario, "INAV_TRACE": f"udp:127.0.0.1:{self.udp_port}"}


def lost_by_linux(s):
    """Packets that reached this PC and were thrown away because this script was too slow."""
    inode = str(os.fstat(s.fileno()).st_ino)
    return next(int(f[-1]) for f in map(str.split, open("/proc/net/udp")) if f[9] == inode)


def crc8(data):
    c = 0
    for b in data:
        c ^= b
        for _ in range(8): c = (c << 1 ^ 0xD5 if c & 0x80 else c << 1) & 0xFF
    return c


def receive(s):
    try: part = s.recv(4096)
    except TimeoutError: raise TimeoutError("connected, but no answer within 2 s") from None
    if not part: raise ConnectionError("the program closed the connection")
    return part


def until(s, end):
    got = b""
    while not got.endswith(end): got += receive(s)
    return got


def msp(s, command):
    body = struct.pack("<BHH", 0, command, 0)
    s.sendall(b"$X<" + body + bytes([crc8(body)]))
    got = b""
    while len(got) < 8 or len(got) < 9 + struct.unpack_from("<H", got, 6)[0]: got += receive(s)
    if got[:3] != b"$X>" or struct.unpack_from("<H", got, 4)[0] != command or got[-1] != crc8(got[3:-1]):
        raise ValueError(f"wrong answer to MSP command {command}: {got[:12]!r}")
    return got[8:-1]


def answers(program):
    variant, version, build = program.ask([MSP_FC_VARIANT, MSP_FC_VERSION, MSP_BUILD_INFO])
    want = re.search(r'^PIN = .*"inav": "([0-9a-f]{40})"', (ROOT / "tools/upstream.py").read_text(), re.M)[1]
    got = build[19:].decode("ascii", "replace")
    m = {"variant": variant.decode("ascii", "replace"), "version": ".".join(map(str, version)), "inav_commit": got, "pinned_commit": want}
    wrong = "" if m["variant"] == "INAV" and len(got) >= 7 and want.startswith(got) else f"the program says {m['variant']} {got}, it must be INAV {want[:8]}"
    return m, wrong, f"INAV {m['version']}, commit {got}"


def stream_complete(program):
    r = program.recording()
    m = {"packets": r.packets, "records": sum(map(len, r.spans.values())), "records_lost_in_program": r.dropped, "unreadable_packets": r.unreadable,
         "packets_lost_on_this_pc": r.not_taken, "status_reports": len(r.reports),
         "waits_for_a_free_buffer": r.reports[-1]["trace_discarded"] if r.reports else None}      # such a record stays in the ring and is sent later
    lost = {k: v for k, v in m.items() if v and ("lost" in k or "unreadable" in k)}
    wrong = f"lost or unreadable: {lost}, limit 0" if lost else "" if m["records"] and r.reports else "the stream has no task times or no status report"
    return m, wrong, f"{m['packets']} packets with {m['records']} records, 0 lost"


def tasks_called(program):
    on = program.tasks_switched_on()
    if not on: raise RuntimeError("INAV's command line lists no tasks")
    spans = program.recording().spans
    m = {name: len(spans.get(TASK + n, ())) for n, name in on.items()}
    never = [name for name, n in m.items() if n == 0]
    return m, f"never called: {', '.join(never)}" if never else "", f"all {len(m)} tasks that are switched on were called"


def imu_to_motor(program):
    r = program.recording()
    spans, lost = r.spans, r.dropped + r.not_taken
    times, steps = sorted(spans.get(IMU_TO_MOTOR, ())), len(spans.get(TASK + PID_TASK, ()))
    if not times: raise RuntimeError("no time from IMU packet to motor command in the stream")
    m = {"control_steps": steps, "times": len(times), "typical_us": round(times[len(times) // 2], 1), "p99_us": round(times[int(len(times) * .99)], 1), "worst_us": round(times[-1], 1)}
    wrong = "" if steps and len(times) >= steps * 0.98 else f"{len(times)} times for {steps} control steps, limit 98 %"
    if lost: wrong = "a part of the stream was lost, so the worst time is not known"
    return m, wrong, f"recorded: typical {m['typical_us']} us, worst {m['worst_us']} us. The times are not judged: no limit is agreed"


COUNTERS = ("IMU", "COMPASS", "GPS", "RC", "MOTORS", "REFUSED")      # [SPEC-IR-18]

def packets_counted(program):
    reports = program.recording().reports
    rows = {d["name"]: d for d in reports[-1]["drivers"]} if reports else {}
    if missing := [c for c in COUNTERS if c not in rows]: raise NotPossible(f"counters not in the stream: {', '.join(missing)}")
    m = {c: rows[c]["events"] for c in COUNTERS} | {"IMU_missing": rows["IMU"]["errors"]}
    none = [c for c in COUNTERS if c != "REFUSED" and m[c] == 0]
    wrong = [f"{m['IMU_missing']} IMU packets missing, limit 0"] if m["IMU_missing"] else []
    if none: wrong.append(f"no packet at all: {', '.join(none)}")
    return m, "; ".join(wrong), (f"{m['IMU']} IMU packets, none missing by their time stamps. INAV's own count: the other kinds are compared with the E902's count "
                                 f"in the step 'E902 to INAV'. Refused packets: {m['REFUSED']}, not judged")


# ---- both ends of every link ([SPEC-IR-39]). Each needs the E902's program, so the flight goes through the simulated board. ----
SENSORS = ("imu", "compass", "gps", "rc")

def links_of(program, scenario=None):
    r = program.recording(scenario, board=True)
    if not r.links or r.links[-1]["pages"] == 0: raise NotPossible("no counts from the E902 in the stream: no E902's program, or one from before the counts")
    return r.links[-1], r

def model(program):
    return " In the simulator the FPGA and this link are a model; the real link code and the real FPGA design are in the test bridge_counts." if program.place == SIMULATOR else ""

def e902_to_inav(program):
    l, _ = links_of(program)
    m = {f"{k}_{what}": l[what][k] for k in link_report.KINDS for what in ("sent", "arrived", "lost")} | {"comparisons": l["pages"], "more_arrived_than_sent": l["extra"], "e902_restarts": l["e902_restarts"]}
    wrong = [f"{n} {k} packets lost between the E902 and INAV, limit 0" for k, n in l["lost"].items() if n]
    if l["extra"]: wrong.append(f"{l['extra']} more packets arrived than the E902 sent")
    if l["e902_restarts"]: wrong.append(f"the E902 started again {l['e902_restarts']} times: what was lost then is not known")
    if none := [k for k in SENSORS if l["sent"][k] == 0]: wrong.append(f"the E902 sent none: {', '.join(none)}")
    return m, "; ".join(wrong), "every packet the E902 sent arrived: " + ", ".join(f"{k} {l['sent'][k]}" for k in SENSORS) + f"; compared {l['pages']} times"

def inav_to_e902(program):
    l, _ = links_of(program)
    e = l["e902"]
    m = {"given_by_inav": l["motors_given"]} | {k: e[k] for k in ("taken", "last_number", "missing", "renumbered", "not_motors", "refused")}
    wrong = [f"{e['missing']} motor commands missing at the E902, limit 0"] if e["missing"] else []
    if e["taken"] == 0: wrong.append("the E902 took no motor command")
    if e["last_number"] > l["motors_given"]: wrong.append(f"the E902 saw command {e['last_number']}, INAV had given {l['motors_given']}")
    if e["not_motors"]: wrong.append(f"{e['not_motors']} packets from INAV were no motor command")
    return m, "; ".join(wrong), (f"{e['taken']} motor commands taken by the E902, no number missing. Not judged: {e['refused']} refused by the E902 as old or impossible, "
                                 f"INAV's numbers began again {e['renumbered']} times (INAV started again). Counted from the E902's first page of counts on")

def e902_to_fpga(program):
    l, _ = links_of(program)
    m = {k: l["fpga"][k] for k in ("sent", "not_sent", "no_room", "bus_errors", "fpga_errors")}
    wrong = [f"{k}: {m[k]}, limit 0" for k in ("not_sent", "no_room", "bus_errors", "fpga_errors") if m[k]]
    if m["sent"] == 0: wrong.append("nothing was sent to the FPGA")
    return m, "; ".join(wrong), f"{m['sent']} packets to the FPGA, none refused by it. The FPGA has no count of its own: its end is the error it reports." + model(program)

def fpga_to_e902(program):
    l, _ = links_of(program)
    m = {k: l["fpga"][k] for k in ("received", "bad_crc", "no_status", "no_answer")}
    wrong = [f"{k}: {m[k]}, limit 0" for k in ("bad_crc", "no_status", "no_answer") if m[k]]
    if m["received"] == 0: wrong.append("nothing came from the FPGA")
    return m, "; ".join(wrong), f"{m['received']} packets from the FPGA, every checksum right, every round of questions answered." + model(program)

def leg_times(program):
    _, r = links_of(program)
    times = sorted(r.spans.get(IMU_TO_MOTOR, ()))
    if not times: raise RuntimeError("no time from IMU packet to motor command in the stream")
    m = {"inav_typical_us": round(times[len(times) // 2], 1), "inav_worst_us": round(times[-1], 1),
         "sample_to_command_at_e902_worst_us": max(x["e902"]["worst_us"] for x in r.links)}
    lost = "a part of the stream was lost, so the worst time is not known" if r.dropped + r.not_taken else ""
    where = " In the simulator INAV's time is this PC's and the E902's is simulated time in steps of 250 us." if program.place == SIMULATOR else ""
    return m, lost, (f"recorded: INAV alone typical {m['inav_typical_us']} us, worst {m['inav_worst_us']} us; IMU sample to motor command at the E902 worst "
                     f"{m['sample_to_command_at_e902_worst_us']} us. Not measured by anything yet: IMU chip to E902, E902 to INAV and INAV to E902 each alone, E902 to FPGA." + where)

def faults_counted(program):
    l, r = links_of(program, "link_faults")
    put_in = re.search(r"link faults put in:((?: \w+ \d+)+)", r.said)
    if not put_in: raise RuntimeError("the flight did not say which faults it put in")
    want = {k: int(n) for k, n in re.findall(r"(\w+) (\d+)", put_in[1])}
    got = {k: l["lost"][k] for k in link_report.KINDS if k in want} | {"motors": l["e902"]["missing"], "to_fpga": l["fpga"]["fpga_errors"], "from_fpga": l["fpga"]["bad_crc"]}
    m = {f"{k}_put_in": n for k, n in want.items()} | {f"{k}_counted": n for k, n in got.items()}
    differ = [f"{k}: {want[k]} put in, {got.get(k)} counted" for k in want if got.get(k) != want[k]]
    return m, "; ".join(differ), "lost and damaged on purpose, and each one counted, no more and no less: " + ", ".join(f"{k} {n}" for k, n in want.items()) + "." + model(program)


NOTHING = "Nothing to do. "
STEPS = [
    Step("Program answers", "P1", NOTHING + "The program is started and asked over its ground station port which version it is.", 20,
         "INAV's commit is the pinned one [SPEC-IR-01]", answers),
    Step("Profiler stream complete", "P13", NOTHING + "The program flies one simulated flight; every record it sends has to arrive.", 40,
         "0 lost [SPEC-IR-05]", stream_complete),
    Step("Every INAV task is called", "P13", NOTHING + "INAV's list of switched-on tasks is compared with the stream.", 40,
         "each at least once [SPEC-IR-05]", tasks_called),
    Step("IMU to motor command", "B6", NOTHING + "The time from each IMU packet to its motor command is recorded.", 40,
         "a time for 98 % of the control steps (test/check_trace.sh)", imu_to_motor, "worst time below 500 us, one control step"),
    Step("Packets on the links", "L2", NOTHING + "The program's own packet counters are read from the stream.", 40,
         "0 IMU packets missing [SPEC-IR-15]", packets_counted, "0 packets refused in a flight without faults"),
    Step("E902 to INAV", "L2", NOTHING + "A flight through the E902's program: what it sent is compared with what INAV took, for each kind of packet.", 60,
         "0 lost, none too many, no restart of the E902 [SPEC-IR-39]", e902_to_inav),
    Step("INAV to E902", "L3", NOTHING + "INAV numbers its motor commands; the E902 counts the numbers that never came.", 60,
         "0 missing [SPEC-IR-39]", inav_to_e902),
    Step("E902 to FPGA", "L4", NOTHING + "The E902's link counts what it sent and what the FPGA refused.", 60,
         "0 not sent, 0 refused by the FPGA, 0 SPI errors [SPEC-IR-39]", e902_to_fpga),
    Step("FPGA to E902", "L5", NOTHING + "The E902's link counts what came from the FPGA and what was damaged.", 60,
         "0 wrong checksums, 0 rounds without an answer [SPEC-IR-39]", fpga_to_e902),
    Step("Leg times", "L6", NOTHING + "The times that are measured today are recorded.", 60,
         "recorded, with a complete stream; no limit is agreed", leg_times,
         "IMU sample to motor command at the E902: worst below 500 us (one control step); INAV alone: worst below 250 us (one IMU period)"),
    Step("Faults show up in the counts", "L7", NOTHING + "A flight loses and damages packets on purpose on every link; the counts must say exactly that.", 90,
         "each fault counted, no more and no less [SPEC-IR-39]", faults_counted),
]
