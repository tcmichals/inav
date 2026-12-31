# SPDX-License-Identifier: GPL-3.0-or-later
# @impl [SPEC-IR-38] docs/SPECIFICATION.md: draws studio/live_data.py in AbstractX Studio
"""Loaded by AbstractX Studio: abstractx_studio.py --plugin inav-real/studio/live_plugin.py
INAV_STUDIO=sim:<flight> or INAV_STUDIO=<user@board> connects at the start."""
import atexit, math, os, pathlib, sys, time
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import numpy as np
from imgui_bundle import imgui, implot
try: from sdk.plugin import AbstractXStudioPlugin                       # the same order as Studio: it only takes its own class
except ImportError: from tools.visualizer.sdk.plugin import AbstractXStudioPlugin
from live_data import KEEP, Board, Live, SimulatedFlight

GOOD, WARN, BAD, DIM, PLAIN = (imgui.ImVec4(*c, 1) for c in ((.3, .9, .4), (1, .8, .3), (1, .4, .3), (.55, .58, .64), (.92, .93, .95)))
FLIGHTS = ("rth", "hover", "wind", "sticks", "axes", "gps_loss", "imu_loss", "no_fix", "battery")
STICKS = ("roll", "pitch", "yaw", "throttle")                          # INAV's own order, fc/rc_controls.h
TRACE_PORT = 25300


class LivePlugin(AbstractXStudioPlugin):
    def __init__(self):
        super().__init__("Flight live", "0.1")
        self.live, self.message, self.flight = None, "", 0
        start = os.environ.get("INAV_STUDIO", "")
        self.address = start if start and not start.startswith("sim") else "root@" + os.environ.get("ABSTRACTX_BOARD_IP", "")
        if start.startswith("sim"):
            name = start.partition(":")[2] or FLIGHTS[0]
            self.connect(lambda: SimulatedFlight(name))
        elif start: self.connect(lambda: Board(start))
        atexit.register(self.disconnect)

    def connect(self, make):
        self.disconnect()
        try:
            place = make()
            self.live, self.message = Live(place, 0 if place.simulated else TRACE_PORT), ""
        except (OSError, ValueError) as e: self.message = str(e)

    def disconnect(self):
        if self.live: self.live.stop()
        self.live = None

    def value(self, name, text, color=PLAIN):
        """`text(value)`; '-' if nothing came, grey if it is old."""
        value, old = self.live.get(name)
        imgui.push_text_wrap_pos(0)
        if value is None: imgui.text_colored(DIM, "-")
        elif old: imgui.text_colored(DIM, f"{text(value)}   (old)")
        else: imgui.text_colored(color(value) if callable(color) else color, text(value))
        imgui.pop_text_wrap_pos()

    def row(self, label, name, text, color=PLAIN):
        imgui.table_next_row(); imgui.table_next_column(); imgui.text_disabled(label)
        imgui.table_next_column(); self.value(name, text, color)

    def render_ui(self, delta_time=0.0, state=None):
        self.top()
        if not self.live: return
        if not imgui.begin_table("live", 3, imgui.TableFlags_.resizable | imgui.TableFlags_.borders_inner_v): return
        for part in (self.aircraft, self.inputs, self.speed_and_heat): imgui.table_next_column(); part()
        imgui.end_table()

    def top(self):
        if self.live:
            place = self.live.place
            imgui.text_colored(WARN if place.simulated else GOOD, place.name)
            imgui.same_line()
            if imgui.button("Disconnect"): self.disconnect(); return
            imgui.same_line()
            if self.live.connected:
                v, _ = self.live.get("version")
                imgui.text_colored(GOOD, f"INAV {v} answers")
            else: imgui.text_colored(BAD, self.live.error["INAV"] or "connecting")
            if self.live.error["computer"]: imgui.text_colored(BAD, self.live.error["computer"])
            if hint := place.hint(): imgui.text_disabled(hint)
        else:
            imgui.set_next_item_width(130)
            _, self.flight = imgui.combo("##flight", self.flight, list(FLIGHTS))
            imgui.same_line()
            if imgui.button("Watch a simulated flight"): self.connect(lambda: SimulatedFlight(FLIGHTS[self.flight]))
            imgui.same_line(); imgui.set_next_item_width(180)
            _, self.address = imgui.input_text("##board", self.address)
            imgui.same_line()
            if imgui.button("Connect to the board"): self.connect(lambda: Board(self.address))
        if self.message: imgui.text_colored(BAD, self.message)
        imgui.text_disabled("This view only reads. It sends no sticks, no motor values and no settings.")
        imgui.separator()

    def aircraft(self):
        status, old = self.live.get("status")
        if status is None or old: imgui.text_colored(DIM, "ARMED?  not known")
        elif status["armed"]: imgui.text_colored(BAD, "ARMED: motors can turn")
        else:
            imgui.text_colored(GOOD, "Disarmed")
            for why in status["why_not"]: imgui.text_wrapped(f"- {why}")
            if not status["why_not"]: imgui.text("Ready to arm")
        self.horizon()
        if imgui.begin_table("values", 2):
            self.row("roll / pitch", "attitude", lambda a: f"{a['roll']:+.1f} / {a['pitch']:+.1f} deg (pitch +: nose down)")
            self.row("heading", "attitude", lambda a: f"{a['heading']} deg")
            self.row("height, climb", "altitude", lambda a: f"{a['height']:.1f} m, {a['climb']:+.1f} m/s")
            names, _ = self.live.get("box_names")
            self.row("modes", "status", lambda s: ", ".join(n for i, n in enumerate(names or []) if s["boxes"] >> i & 1) or "none")
            self.row("sensors in use", "status", lambda s: ", ".join(s["sensors"]) or "none", lambda s: BAD if "hardware fault" in s["sensors"] else PLAIN)
            self.row("GPS", "gps", lambda g: f"{g['fix']}, {g['sats']} satellites, HDOP {g['hdop']:.1f}, {g['speed']:.1f} m/s", lambda g: GOOD if g["fix"] == "3D" else WARN)
            self.row("battery", "battery", lambda b: f"{b['volt']:.2f} V, {b['amp']:.1f} A, {b['mah']} mAh" if b["volt"] else "0 V: no measurement", lambda b: PLAIN if b["volt"] else WARN)
            self.row("acceleration", "imu", lambda m: "x {:+.2f}  y {:+.2f}  z {:+.2f} g".format(*m["acc_g"]))
            self.row("turning", "imu", lambda m: "x {:+d}  y {:+d}  z {:+d} deg/s".format(*m["gyro_dps"]))
            imgui.end_table()

    def horizon(self):
        attitude, old = self.live.get("attitude")
        width, height = max(imgui.get_content_region_avail().x, 80), 150
        at, draw = imgui.get_cursor_screen_pos(), imgui.get_window_draw_list()
        V, C = imgui.ImVec2, lambda *c: imgui.get_color_u32(imgui.ImVec4(*c, 1))
        end, mid = V(at.x + width, at.y + height), V(at.x + width / 2, at.y + height / 2)
        imgui.dummy(V(width, height))
        draw.push_clip_rect(at, end, True)
        draw.add_rect_filled(at, end, C(.15, .16, .18))
        if attitude and not old:
            roll, up = math.radians(-attitude["roll"]), -attitude["pitch"] * 2.5     # nose down: the horizon goes up
            def point(x, y): return V(mid.x + x * math.cos(roll) - y * math.sin(roll), mid.y + x * math.sin(roll) + y * math.cos(roll))
            far = width + height + 500
            draw.add_rect_filled(at, end, C(.16, .38, .62))
            draw.add_quad_filled(point(-far, up), point(far, up), point(far, far), point(-far, far), C(.38, .27, .16))
            draw.add_line(point(-far, up), point(far, up), C(1, 1, 1), 2)
            for deg in (-20, -10, 10, 20): draw.add_line(point(-22, up + deg * 2.5), point(22, up + deg * 2.5), C(.8, .8, .8), 1)
        else: draw.add_text(V(mid.x - 50, mid.y + 12), C(.6, .6, .6), "no attitude")
        for x in (-50, 18): draw.add_line(V(mid.x + x, mid.y), V(mid.x + x + 32, mid.y), C(1, .8, .2), 3)
        draw.pop_clip_rect()

    def bar(self, label, us, old):
        imgui.text_disabled(label); imgui.same_line(80)
        imgui.progress_bar(0 if old else min(max((us - 1000) / 1000, 0), 1), (-1, 0), f"{us}{'  (old)' if old else ''}")

    def inputs(self):
        imgui.separator_text("RC channels, us")
        sticks, old = self.live.get("sticks")
        if sticks is None: imgui.text_colored(DIM, "-")
        for i, us in enumerate((sticks or ())[:8]): self.bar(STICKS[i] if i < len(STICKS) else f"channel {i + 1}", us, old)
        imgui.separator_text("Motor commands, us")
        motors, old = self.live.get("motors")
        if motors is None: imgui.text_colored(DIM, "-")
        for i, us in enumerate(motors or ()): self.bar(f"motor {i + 1}", us, old)
        self.plot("Attitude, deg", (("roll", "roll"), ("pitch", "pitch")))
        self.plot("Height, m", (("height", "height"),))

    def speed_and_heat(self):
        imgui.separator_text("INAV's speed" + (" (times of this PC)" if self.live.place.simulated else ""))
        us = lambda v: "-" if v is None else f"{v:.0f} us"
        if imgui.begin_table("speed", 2):
            self.row("control steps", "times", lambda t: f"{t['steps_per_s']:.0f} a second")
            self.row("IMU packet to motor", "times", lambda t: f"typical {us(t['typical_us'])}, worst {us(t['worst_us'])}")
            self.row("longest gap", "times", lambda t: us(t["longest_gap_us"]))
            self.row("CPU load, INAV says", "status", lambda s: f"{s['load']} %")
            imgui.end_table()
        if self.live.lost_in_program: imgui.text_colored(BAD, f"{self.live.lost_in_program} time records lost in the program")
        packets, old = self.live.get("packets")
        if packets and imgui.begin_table("packets", 4, imgui.TableFlags_.row_bg):
            for t in ("packets", "a second", "in all", "missing"): imgui.table_setup_column(t)
            imgui.table_headers_row()
            for name, p in packets.items():
                imgui.table_next_row(); imgui.table_next_column(); imgui.text(name)
                imgui.table_next_column(); imgui.text("-" if p["per_s"] is None or old else f"{p['per_s']:.0f}")
                imgui.table_next_column(); imgui.text(str(p["count"]))
                imgui.table_next_column()
                if name == "IMU": imgui.text_colored(BAD if p["missing"] else GOOD, str(p["missing"]))
                else: imgui.text_disabled("not counted")
            imgui.end_table()
        self.plot("Worst IMU to motor in each second, us", (("worst", "imu_to_motor_us"),))
        imgui.separator_text("This PC" if self.live.place.simulated else "The board's computer")
        computer, old = self.live.get("computer")
        if computer is None: imgui.text_colored(DIM, "-"); return
        if old: imgui.text_colored(DIM, "old values")
        for name, t in sorted(computer["temps"].items(), key=lambda x: -x[1])[:6]: imgui.text_colored(DIM if old else BAD if t >= 80 else WARN if t >= 70 else PLAIN, f"{t:5.1f} C  {name}")
        if computer["load"]: imgui.text_wrapped("load %: " + "  ".join(f"{c}:{v:.0f}" for c, v in computer["load"].items()))
        if computer["mhz"]: imgui.text_wrapped("clock MHz: " + "  ".join(f"{c}:{v:.0f}" for c, v in computer["mhz"].items()))
        self.plot("Hottest sensor, C", (("hottest", "hottest"),))
        if e := computer["e902"]:
            imgui.separator_text("E902")
            imgui.text_colored(GOOD if e.get("state") == "running" else WARN, f"{e.get('state', '-')}, program {e.get('firmware', '-')}")
            for l in computer["e902_report"]: imgui.text_wrapped(l)

    def plot(self, title, curves):
        if not implot.begin_plot(title, (-1, 130), implot.Flags_.no_mouse_text | implot.Flags_.no_menus): return
        implot.setup_axes("", "", implot.AxisFlags_.no_highlight, implot.AxisFlags_.auto_fit)
        implot.setup_axis_limits(implot.ImAxis_.x1, -KEEP, 0, imgui.Cond_.always)
        now = time.monotonic()
        for label, name in curves:
            if points := list(self.live.curves[name]):
                implot.plot_line(label, np.array([t - now for t, _ in points]), np.array([float(v) for _, v in points]))
        implot.end_plot()
