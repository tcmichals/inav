#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# @verifies [SPEC-IR-19] docs/SPECIFICATION.md
"""test_checkout.py <SITL.elf> steps|plugin <tcp base port> <udp port>
steps: the checkout passes on a good program, and each step fails when its own thing is broken.
plugin: Studio loads the plugin, draws it and a click runs the steps. Exit code 4 (skipped) without the GUI library."""
import json, pathlib, sys, tempfile, time
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
from checkout_engine import BOARD_REAL, BOARD_SIMULATED, FAILED, NOT_POSSIBLE, PASSED, SIMULATOR, Step, run_step
from checkout_steps import ABSTRACTX, IMU_TO_MOTOR, STEPS, TASK, LocalProgram

elf, test, tcp, udp = pathlib.Path(sys.argv[1]).resolve(), sys.argv[2], int(sys.argv[3]), int(sys.argv[4])
ANSWERS, STREAM, TASKS, MOTOR, LINKS = STEPS
bad = 0

def expect(what, r, state, words=""):
    global bad
    ok = r.state == state and words in r.reason and r.place == SIMULATOR and not r.counts_for_board
    bad += not ok
    print(f"{'ok  ' if ok else 'BAD '} {what}\n       {r.step}: {r.state}: {r.reason} ({r.seconds} s)", flush=True)

def check(what, ok):
    global bad
    bad += not ok
    print(f"{'ok  ' if ok else 'BAD '} {what}", flush=True)

def steps():
    good = LocalProgram(elf, tcp, udp)
    for _ in range(3):      # the simulator flies 12 times faster than real time: on a busy PC it can lose records
        if (r := run_step(STREAM, good)).state == PASSED: break
        print(f"again, this PC is busy: {r.reason}"); good.kept = None
    for s in STEPS: expect("good program", run_step(s, good), PASSED)

    class NoStream(LocalProgram):
        def stream(self): return {"INAV_SIM": self.scenario}
    expect("stream switched off", run_step(STREAM, NoStream(elf, tcp, udp)), FAILED, "no packet of the profiler stream")
    small = LocalProgram(elf, tcp, udp); small.receive_buffer = 1
    expect("this PC takes the stream too slowly", run_step(STREAM, small), FAILED, "packets_lost_on_this_pc")
    lost = LocalProgram(elf, tcp, udp, "imu_dropped")
    expect("simulator drops IMU packets", run_step(LINKS, lost), FAILED, "IMU packets missing")

    class WrongPort(LocalProgram):
        def connect(self):
            self.tcp_port += 50
            try: return super().connect()
            finally: self.tcp_port -= 50
    expect("wrong port", run_step(ANSWERS, WrongPort(elf, tcp, udp)), FAILED, "nothing accepts a connection")
    with tempfile.TemporaryDirectory() as d:
        def program(name, text):
            f = pathlib.Path(d, name)
            f.write_text(f"#!{sys.executable}\nimport socket, sys, time\ns = socket.create_server(('127.0.0.1', int(sys.argv[2].split('=')[1])))\nc = s.accept()[0]\n{text}\n")
            f.chmod(0o755)
            return LocalProgram(f, tcp, udp)
        expect("program that never answers", run_step(ANSWERS, program("silent", "time.sleep(60)")), FAILED, "no answer within 2 s")
        slow = Step("Slow", "-", "-", 3, "-", ANSWERS.check)
        expect("answer that never ends: the time limit", run_step(slow, program("endless", "while True: c.sendall(b'$'); time.sleep(0.1)")), FAILED, "no result within 3 s")
        ended = pathlib.Path(d, "ended"); ended.write_text("#!/bin/sh\nexit 7\n"); ended.chmod(0o755)
        expect("program that ends at once", run_step(STREAM, LocalProgram(ended, tcp, udp)), FAILED, "ended with 7")

    # The rest breaks the real recording of the good program, one thing at a time.
    r = good.kept
    r.dropped = 3; expect("3 records lost in the program", run_step(STREAM, good), FAILED, "'records_lost_in_program': 3")
    expect("the same, for the worst time", run_step(MOTOR, good), FAILED, "worst time is not known"); r.dropped = 0
    kept = r.spans[IMU_TO_MOTOR]; r.spans[IMU_TO_MOTOR] = kept[:len(kept) * 9 // 10]
    expect("a tenth of the motor times missing", run_step(MOTOR, good), FAILED, "limit 98 %"); r.spans[IMU_TO_MOTOR] = kept
    kept = r.spans.pop(TASK + 7); expect("one task never called", run_step(TASKS, good), FAILED, "never called: GPS"); r.spans[TASK + 7] = kept
    rows = r.reports[-1]["drivers"]; r.reports[-1]["drivers"] = []
    expect("a program without packet counters", run_step(LINKS, good), NOT_POSSIBLE, "counters not in the stream"); r.reports[-1]["drivers"] = rows
    class OtherCommit(LocalProgram):
        def ask(self, commands): return [b"INAV", bytes((9, 1, 1)), b"Dec 26 202623:13:34" + b"0a71586f"]
    expect("another commit than the pinned one", run_step(ANSWERS, OtherCommit(elf, tcp, udp)), FAILED, "it must be INAV 940b9281")

    class Place:
        def __init__(self, place): self.place = place
        def stop(self): pass
    one = Step("One", "-", "-", 1, "-", lambda p: ({"a": 1}, "", ""))
    counts = {p: run_step(one, Place(p)).counts_for_board for p in (SIMULATOR, BOARD_SIMULATED, BOARD_REAL)}
    check(f"only real sensors count for the board: {counts}", counts == {SIMULATOR: False, BOARD_SIMULATED: False, BOARD_REAL: True})
    try: run_step(one, Place("board")); check("a place that is none of the three is refused", False)
    except ValueError: check("a place that is none of the three is refused", True)
    check("a check that measured nothing fails", run_step(Step("Empty", "-", "-", 1, "-", lambda p: ({}, "", "")), good).state == FAILED)

def plugin():
    try: import imgui_bundle, numpy                                               # noqa: F401
    except ImportError as e: print(f"skipped: {e}"); sys.exit(4)
    sys.path.insert(0, str(ABSTRACTX))
    from imgui_bundle import hello_imgui, imgui, immapp, implot
    import tools.visualizer.abstractx_studio as studio
    p = studio.load_external_plugin(str(pathlib.Path(__file__).with_name("checkout_plugin.py")))
    check("Studio loads the plugin from outside its own folder", p is not None)
    if p is None: return
    studio.g_custom_plugins.append(p)
    studio.g_initial_tab = ""                                                     # else Studio goes back to its own tab in every frame
    with tempfile.TemporaryDirectory() as d:
        p.program, p.file = LocalProgram(elf, tcp, udp), lambda: pathlib.Path(d, "run.json")
        texts, frames, clicked, end = [], 0, False, time.monotonic() + 50
        real = {n: getattr(imgui, n) for n in ("text_wrapped", "text_colored")}

        def gui():
            nonlocal frames, clicked
            frames += 1
            texts.clear()
            studio.render_gui()                                                   # with the tab of each loaded plugin
            if clicked and not p.thread.is_alive() or time.monotonic() > end: hello_imgui.get_runner_params().app_shall_exit = True

        def register():
            t = imgui.test_engine.register_test(hello_imgui.get_imgui_test_engine(), "checkout", "start")
            def body(ctx):
                nonlocal clicked
                ctx.item_click("**/Start checkout")
                clicked = p.thread is not None
            t.test_func = body

        def before():
            if frames == 5:
                imgui.test_engine.get_io(hello_imgui.get_imgui_test_engine()).config_run_speed = imgui.test_engine.TestRunSpeed.fast
                imgui.test_engine.queue_tests(hello_imgui.get_imgui_test_engine(), imgui.test_engine.TestGroup.tests)
        run = hello_imgui.RunnerParams()
        run.app_window_params.window_geometry.size = (1400, 900)
        run.use_imgui_test_engine, run.ini_disable = True, True
        run.callbacks.show_gui, run.callbacks.register_tests, run.callbacks.before_imgui_render = gui, register, before
        imgui.text_wrapped = lambda t: (texts.append(t), real["text_wrapped"](t))
        imgui.text_colored = lambda c, t: (texts.append(t), real["text_colored"](c, t))
        implot.create_context()
        try: immapp.run(run)
        finally:
            implot.destroy_context()
            for n, f in real.items(): setattr(imgui, n, f)
        drawn = "\n".join(texts)
        check(f"drawn in {frames} frames, and the click on Start started the steps", frames > 5 and clicked)
        check("every step has a result, the first one passed", len(p.results) == len(STEPS) and p.results[ANSWERS.name].state == PASSED)
        for s in STEPS:
            r = p.results.get(s.name)
            if r: print(f"       {r.step}: {r.state}: {r.reason}")                # passed or not: the test "steps" looks at that
            check(f"a simulator result, and on the screen: name, instruction, result and reason of '{s.name}'", bool(r) and r.place == SIMULATOR and all(t in drawn for t in (s.name, s.instruction, r.state, r.reason)))
        saved = json.loads(pathlib.Path(d, "run.json").read_text()) if pathlib.Path(d, "run.json").exists() else {}
        check("the run is saved with date, commit and values, and as a simulator result", bool(saved) and saved["date"] and len(saved["source_folders_now"]["inav-real"]["commit"]) == 40
              and saved["results"][0]["measured"]["version"] and all(r["place"] == SIMULATOR and not r["counts_for_board"] for r in saved["results"]))

{"steps": steps, "plugin": plugin}[test]()
print("FAILED" if bad else "passed")
sys.exit(1 if bad else 0)
