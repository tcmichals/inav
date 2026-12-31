#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# @verifies [SPEC-IR-38] docs/SPECIFICATION.md
"""test_live.py <SITL.elf> live|screen
live: the data without a screen, against a stand-in for INAV, a stand-in for ssh, and a simulated flight.
screen: Studio loads the plugin, draws it, and clicks connect and disconnect. Exit code 4 (skipped) without the GUI library."""
import pathlib, re, signal, socket, sys, tempfile, threading, time
HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import live_data
from live_data import ABSTRACTX, NOT_ARMING, QUESTIONS, ROOT, Board, Live, SimulatedFlight, crc8, event_streams, read_health, struct, take_answers

elf, test = pathlib.Path(sys.argv[1]).resolve(), sys.argv[2]
INAV = ROOT / "external/inav/src/main"
bad = 0

def check(what, ok, value=""):
    global bad
    bad += not ok
    print(f"{'ok  ' if ok else 'BAD '} {what}{f': {value}' if value != '' else ''}", flush=True)

def wait_for(condition, seconds=15):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        if condition(): return True
        time.sleep(0.05)
    return False

def frame(number, data, kind=b">"):
    body = struct.pack("<BHH", 0, number, len(data)) + data
    return b"$X" + kind + body + bytes([crc8(body)])


class StandIn:
    """Answers like INAV and writes down every message it gets."""
    ANSWERS = {108: struct.pack("<hhh", 123, -45, 270), 0x2000: struct.pack("<HHHHBI", 500, 0, 0b1101, 7, 0, 1 << 18 | 1 << 13) + bytes(8) + b"\0", 104: struct.pack("<8H", 1000, 1100, 1200, 1300, 0, 0, 0, 0),
               105: struct.pack("<4H", 1500, 1501, 1502, 1000), 109: struct.pack("<ihi", 1234, -56, 0), 102: struct.pack("<9h", 0, 0, 512, 1, 2, 3, 4, 5, 6), 106: struct.pack("<BBiihHHH", 2, 9, 10**7, -10**7, 50, 120, 900, 110),
               0x2002: struct.pack("<BHhII", 0, 1640, 150, 0, 77) + bytes(11), 2: b"INAV", 3: bytes((9, 1, 1)), 116: b"ARM;ANGLE;"}

    def __init__(self, port=0):
        self.server, self.asked, self.raw, self.silent, self.client = socket.create_server(("127.0.0.1", port)), set(), b"", False, None
        self.port = self.server.getsockname()[1]
        threading.Thread(target=self.serve, daemon=True).start()

    def serve(self):
        while True:
            try: self.client = self.server.accept()[0]
            except OSError: return
            buffer = b""
            try:
                while part := self.client.recv(4096):
                    self.raw += part; buffer += part
                    while len(buffer) >= 9:
                        number, size = struct.unpack_from("<HH", buffer, 4)
                        self.asked.add((buffer[:3], number, size)); buffer = buffer[9 + size:]
                        if not self.silent: self.client.sendall(frame(number, self.ANSWERS[number]))
            except OSError: pass


class Place:
    simulated, name, health, trace_from, trace_port = True, "test", None, ("127.0.0.1",), None
    def __init__(self, port): self.port = port
    def start(self): raise ConnectionError("no computer here")
    def stop(self): pass
    def hint(self): return ""


def only_questions():
    header = (INAV / "msp/msp_protocol.h").read_text() + (INAV / "msp/msp_protocol_v2_inav.h").read_text()
    names = {int(v, 0): n for n, v in re.findall(r"^#define\s+(MSP\w+)\s+(0x[0-9A-Fa-f]+|\d+)", header, re.M)}
    allowed = set(re.findall(r"case (MSP\w+):", (ROOT / "src/ground_messages.c").read_text().split("return true")[0]))
    for name, (number, _) in QUESTIONS.items(): check(f"'{name}' is a question INAV also answers in flight", names.get(number) in allowed, names.get(number))
    check("MSP_SENSOR_STATUS is not asked", 151 == next(k for k, v in names.items() if v == "MSP_SENSOR_STATUS") and 151 not in {q[0] for q in QUESTIONS.values()})
    flags = dict((int(b), n) for n, b in re.findall(r"ARMING_DISABLED_(\w+)\s*=\s*\(1 << (\d+)\)", (INAV / "fc/runtime_config.h").read_text()))
    check("every reason not to arm has a text, at INAV's own bit", set(flags) == set(NOT_ARMING), f"{len(flags)} reasons")


def stand_in():
    inav = StandIn(); live = Live(Place(inav.port))
    try:
        check("a value that never came is unknown", Live.get(live, "nothing") == (None, True))
        check("connected", wait_for(lambda: live.connected and live.get("gps")[0]))
        v = {n: live.get(n)[0] for n in QUESTIONS}
        check("attitude", v["attitude"] == {"roll": 12.3, "pitch": -4.5, "heading": 270}, v["attitude"])
        check("why it does not arm", v["status"]["why_not"] == ["accelerometer not calibrated", "no RC signal"] and not v["status"]["armed"], v["status"]["why_not"])
        check("sensors in use", v["status"]["sensors"] == ["accelerometer", "compass", "GPS"])
        check("motors, sticks, height", v["motors"] == (1000, 1100, 1200, 1300) and v["sticks"] == (1500, 1501, 1502, 1000) and v["altitude"] == {"height": 12.34, "climb": -.56})
        check("GPS and battery", v["gps"]["lat"] == 1 and v["gps"]["lon"] == -1 and v["gps"]["fix"] == "3D" and v["battery"]["volt"] == 16.4 and v["battery"]["amp"] == 1.5)
        inav.silent = True
        check("INAV goes silent: the last value stays and is called old", wait_for(lambda: live.get("attitude")[1] and live.get("attitude")[0] is not None, 5))
        check("  and the screen gets a reason", wait_for(lambda: "does not answer" in live.error["INAV"], 5), live.error["INAV"])
        inav.silent = False
        check("  it answers again: connected again", wait_for(lambda: live.connected and not live.get("attitude")[1], 8))
        inav.client.shutdown(socket.SHUT_RDWR)
        check("connection cut: connected again", wait_for(lambda: not live.connected, 5) and wait_for(lambda: live.connected, 8))
        check("nothing but empty questions was sent", inav.asked and all(start == b"$X<" and size == 0 and number in {q[0] for q in QUESTIONS.values()} for start, number, size in inav.asked), sorted(n for _, n, _ in inav.asked))
        # the profiler stream
        span = lambda start, us, i: {"start": start, "duration": us, "id": i, "kind": 1}
        spans = [span(1000 + 500 * i, 9, live_data.TASK + live_data.PID_TASK) for i in range(50)] + [span(2000 + i, 8 + i, live_data.IMU_TO_MOTOR) for i in range(50)]
        packet = event_streams.encode_timeline(spans, 1_000_000, 100_000)
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as other:
            other.bind(("127.0.0.2", 0)); other.sendto(packet, ("127.0.0.1", live.place.trace_port))
            check("a stream packet from another computer is refused", wait_for(lambda: live.refused_senders == 1, 3) and live.get("times")[0] is None)
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as right: right.sendto(packet, ("127.0.0.1", live.place.trace_port))
        wait_for(lambda: live.get("times")[0], 3)
        t = live.get("times")[0] or {}
        check("times from the right one", t and round(t["worst_us"]) == 57 and round(t["longest_gap_us"]) == 500 and round(t["typical_us"]) == 33, t)
    finally: live.stop(); inav.server.close()


def broken_answers():
    good = frame(108, StandIn.ANSWERS[108])
    b = bytearray(b"noise$X>" + good + good[:7])
    first = take_answers(b)
    check("noise and a message in two parts", len(first) == 1 and first[0][1]["heading"] == 270 and take_answers(b) == [])
    b += good[7:]
    check("  the second part completes it", len(take_answers(b)) == 1)
    wrong = bytearray(good); wrong[9] ^= 1
    check("a wrong checksum gives no value", take_answers(bytearray(wrong + good)) == [("attitude", {"roll": 12.3, "pitch": -4.5, "heading": 270})])
    check("a refused question gives no value", take_answers(bytearray(frame(108, b"", b"!"))) == [("attitude", None)])
    check("an answer that is too short gives no value", take_answers(bytearray(frame(108, b"\1\0"))) == [("attitude", None)])


def health():
    one = ["thermal/thermal_zone0/type:cpub_thermal", "thermal/thermal_zone0/temp:48500", "thermal/thermal_zone1/temp:-2000", "/sys/devices/system/cpu/cpu7/cpufreq/scaling_cur_freq:1794000",
           "remoteproc/remoteproc0/state:running", "remoteproc/remoteproc0/firmware:flight.elf", "cpu  9 9 9 9 9 9 9 9 0 0", "cpu7 100 0 0 100 0 0 0 0 0 0", "E902:IMU on"]
    v, before = read_health(one, {})
    check("temperature, clock and E902 of a board", v["temps"] == {"cpub_thermal (0)": 48.5, "sensor (1)": -2.0} and v["mhz"] == {7: 1794.0} and v["e902"] == {"state": "running", "firmware": "flight.elf"} and v["e902_report"] == ["IMU on"], v)
    check("no CPU load from one reading", v["load"] == {})
    one[7] = "cpu7 175 0 0 125 0 0 0 0 0 0"
    check("load from two readings", read_health(one, before)[0]["load"] == {7: 75.0})
    check("a computer without any of it", read_health([], {})[0]["temps"] == {})


FAKE_SSH = '''#!%s
import re, socket, subprocess, sys, threading
if "-G" in sys.argv: print("user root\\nhostname 127.0.0.1\\nport 22"); sys.exit()
if "refuse@me" in sys.argv: sys.exit("refuse@me: Permission denied (publickey).")
_, here, _, there = re.match(r"([\\d.]+):(\\d+):([\\d.]+):(\\d+)", sys.argv[sys.argv.index("-L") + 1]).groups()
def pipe(a, b):
    try:
        while d := a.recv(4096): b.sendall(d)
    except OSError: pass
    for s in (a, b):
        try: s.shutdown(2)
        except OSError: pass
def serve():
    s = socket.create_server(("127.0.0.1", int(here)))
    while True:
        a = s.accept()[0]
        try: b = socket.create_connection(("127.0.0.1", int(there)))
        except OSError: a.close(); continue
        for x in ((a, b), (b, a)): threading.Thread(target=pipe, args=x, daemon=True).start()
threading.Thread(target=serve, daemon=True).start()
p = subprocess.Popen(["sh", "-c", sys.argv[-1]], stdout=subprocess.PIPE)
for l in p.stdout: sys.stdout.buffer.write(l); sys.stdout.buffer.flush()
'''

def board():
    with tempfile.TemporaryDirectory() as d:
        ssh = pathlib.Path(d, "ssh"); ssh.write_text(FAKE_SSH % sys.executable); ssh.chmod(0o755)
        inav = StandIn(); live = Live(Board("root@board", inav.port, (str(ssh),)))
        try:
            check("board: INAV and the computer through one connection", wait_for(lambda: live.connected and live.get("computer")[0]), live.error)
            check("  not called a simulation", not live.place.simulated and live.place.name == "BOARD root@board")
            check("  CPU load arrives", wait_for(lambda: live.get("computer")[0]["load"], 5))
            check("  it says how to start INAV", re.search(r"INAV_TRACE=udp:[\d.]+:\d+$", live.place.hint()) is not None, live.place.hint())
            first = live.place.health.pid
            live.place.health.kill()
            check("  ssh dies: a new one, connected again", wait_for(lambda: live.place.health and live.place.health.pid != first and live.connected and not live.get("computer")[1]))
        finally: live.stop(); inav.server.close()
        live = Live(Board("refuse@me", 1, (str(ssh),)))
        try: check("no access: ssh's own reason is shown", wait_for(lambda: "Permission denied" in live.error["computer"]), live.error["computer"])
        finally: live.stop()
    for wrong in ("-oProxyCommand=x", "root@a; reboot", "", "root@"):
        try: Board(wrong); ok = False
        except ValueError: ok = True
        check(f"refused as an address: '{wrong}'", ok)


def flight():
    live = Live(SimulatedFlight("hover", elf))
    try:
        check("the simulated flight answers", wait_for(lambda: live.connected))
        begin = time.monotonic()
        check("before arming INAV says why not", wait_for(lambda: (live.get("status")[0] or {}).get("why_not"), 5), live.get("status")[0]["why_not"])
        check("then it arms", wait_for(lambda: live.get("status")[0]["armed"], 25))
        took = time.monotonic() - begin
        check("in real time: about 12 s of simulated waiting, s", 8 < took < 20, round(took, 1))
        check("climbing: throttle is channel 4, yaw 3", wait_for(lambda: live.get("sticks")[0][3] == 1600, 5) and live.get("sticks")[0][2] == 1500)
        check("it flies, m", wait_for(lambda: live.get("altitude")[0]["height"] > 3, 10), live.get("altitude")[0]["height"])
        t, p = live.get("times")[0], live.get("packets")[0]
        check("2,000 control steps a second", 1900 < t["steps_per_s"] < 2100, round(t["steps_per_s"]))
        check("4,000 IMU packets a second, none missing", 3800 < p["IMU"]["per_s"] < 4200 and p["IMU"]["missing"] == 0, p["IMU"])
        check("position hold is named", wait_for(lambda: "NAV POSHOLD" in [n for i, n in enumerate(live.get("box_names")[0]) if live.get("status")[0]["boxes"] >> i & 1], 10))
        live.place.process.send_signal(signal.SIGKILL)
        check("the flight program is killed: a new flight, disarmed", wait_for(lambda: not live.connected, 5) and wait_for(lambda: live.connected and not live.get("status")[1] and not live.get("status")[0]["armed"], 10), live.place.hint())
    finally: live.stop()
    check("nothing left running", live.place.process is None and live.place.health is None)


def screen():
    try: import imgui_bundle, numpy                                               # noqa: F401
    except ImportError as e: print(f"skipped: {e}"); sys.exit(4)
    sys.path.insert(0, str(ABSTRACTX))
    from imgui_bundle import hello_imgui, imgui, immapp, implot
    import tools.visualizer.abstractx_studio as studio
    p = studio.load_external_plugin(str(HERE / "live_plugin.py"))
    check("Studio loads the plugin", p is not None)
    if p is None: return
    check("and it does not connect by itself", p.live is None)
    studio.g_custom_plugins.append(p)
    studio.g_initial_tab = ""
    drawn, seen, frames, clicks, end = [], {}, 0, [], time.monotonic() + 60
    names = {"text": 0, "text_wrapped": 0, "text_disabled": 0, "text_colored": 1}
    real = {n: getattr(imgui, n) for n in names}

    def gui():
        nonlocal frames
        frames += 1; drawn.clear()
        studio.render_gui()
        text = "\n".join(drawn)
        if p.live is None and not clicks: seen["start"] = text
        elif p.live and "Disarmed" in text and "SIMULATED FLIGHT" in text and "a second" in text: seen["on ground"] = text
        elif p.live and "ARMED: motors can turn" in text: seen["armed"] = text
        if "after" in clicks or time.monotonic() > end: hello_imgui.get_runner_params().app_shall_exit = True

    def register():
        def body(ctx):
            ctx.item_click("**/Watch a simulated flight"); clicks.append("watch")
            until = time.monotonic() + 40
            while "armed" not in seen and time.monotonic() < until: ctx.yield_()
            ctx.item_click("**/Disconnect"); ctx.yield_(3); clicks.append("after")
        imgui.test_engine.register_test(hello_imgui.get_imgui_test_engine(), "live", "watch").test_func = body

    def before():
        if frames == 5:
            engine = hello_imgui.get_imgui_test_engine()
            imgui.test_engine.get_io(engine).config_run_speed = imgui.test_engine.TestRunSpeed.fast
            imgui.test_engine.queue_tests(engine, imgui.test_engine.TestGroup.tests)
    run = hello_imgui.RunnerParams()
    run.app_window_params.window_geometry.size = (1600, 1000)
    run.use_imgui_test_engine, run.ini_disable, run.fps_idling.enable_idling = True, True, False
    run.callbacks.show_gui, run.callbacks.register_tests, run.callbacks.before_imgui_render = gui, register, before
    for n, at in names.items(): setattr(imgui, n, lambda *a, n=n, at=at: (drawn.append(a[at]), real[n](*a))[1])
    implot.create_context()
    try: immapp.run(run)
    finally:
        implot.destroy_context()
        for n, f in real.items(): setattr(imgui, n, f)
        left = p.live; p.disconnect()
    check("before connecting it shows no values", "deg" not in seen.get("start", "deg") and "only reads" in seen["start"])
    check("on the ground: simulated, disarmed, times", "on ground" in seen)
    check("in flight: armed is shown", "armed" in seen)
    check("Disconnect ends it", "after" in clicks and left is None, clicks)


if test == "live":
    only_questions(); broken_answers(); health(); stand_in(); board(); flight()
else: screen()
print("FAILED" if bad else "passed")
sys.exit(1 if bad else 0)
