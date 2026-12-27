# SPDX-License-Identifier: GPL-3.0-or-later
# @impl [SPEC-IR-19] docs/SPECIFICATION.md: shows the checkout in AbstractX Studio; judges nothing
"""Loaded by AbstractX Studio: abstractx_studio.py --plugin inav-real/checkout/checkout_plugin.py"""
import pathlib, sys, threading
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
from imgui_bundle import imgui
try: from sdk.plugin import AbstractXStudioPlugin                       # the same order as Studio: it only takes its own class
except ImportError: from tools.visualizer.sdk.plugin import AbstractXStudioPlugin
from checkout_engine import FAILED, NOT_POSSIBLE, PASSED, run_step, save
from checkout_steps import STEPS, LocalProgram
from run_checkout import FOLDERS, PROGRAM, default_file

COLOR = {PASSED: (0.3, 0.9, 0.4, 1), FAILED: (1, 0.4, 0.3, 1), NOT_POSSIBLE: (1, 0.8, 0.3, 1)}


class CheckoutPlugin(AbstractXStudioPlugin):
    def __init__(self):
        super().__init__("Checkout", "0.1")
        self.program, self.file = LocalProgram(PROGRAM), default_file
        self.results, self.running, self.message, self.thread = {}, None, "", None

    def start(self):
        self.program.kept = None                 # a new run flies again
        self.results, self.message = {}, ""
        self.thread = threading.Thread(target=self.work, daemon=True)
        self.thread.start()

    def work(self):
        try:
            for step in STEPS:
                self.running = step.name
                self.results[step.name] = run_step(step, self.program)
            self.message = f"saved: {save(self.file(), self.results.values(), self.program, FOLDERS).name}"
        except Exception as e: self.message = f"not saved: {e}"
        self.running = None

    def render_ui(self, delta_time=0.0, state=None):
        busy = self.thread is not None and self.thread.is_alive()
        imgui.text(f"Runs on: {self.program.place}. No proof for the board.")
        imgui.begin_disabled(busy)
        if imgui.button("Start checkout"): self.start()
        imgui.end_disabled()
        imgui.same_line(); imgui.text(self.message)
        if not imgui.begin_table("steps", 4, imgui.TableFlags_.borders | imgui.TableFlags_.row_bg | imgui.TableFlags_.resizable): return
        for title, width in (("Step", 2), ("Row", 0.5), ("Result", 1), ("Why", 5)):
            imgui.table_setup_column(title, imgui.TableColumnFlags_.width_stretch, width)
        imgui.table_headers_row()
        for step in STEPS:
            r = self.results.get(step.name)
            imgui.table_next_row()
            imgui.table_next_column(); imgui.text_wrapped(step.name)
            imgui.table_next_column(); imgui.text(step.row)
            imgui.table_next_column()
            if r: imgui.text_colored(imgui.ImVec4(*COLOR[r.state]), r.state)
            else: imgui.text("running" if self.running == step.name else "-")
            imgui.table_next_column(); imgui.text_wrapped(step.instruction)
            if r: imgui.text_wrapped(f"{r.reason}\nMeasured on: {r.place}")
            imgui.text_disabled(f"Limit: {step.limit}")
            if step.proposal: imgui.text_disabled(f"Proposed, not agreed, not judged: {step.proposal}")
        imgui.end_table()
