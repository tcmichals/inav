#!/usr/bin/env python3
# @verifies [SPEC-IR-20] docs/SPECIFICATION.md
"""find_problems_test.py <SITL.elf> <AbstractX checkout> <tcp base port>
tools/find_problems.py names what is wrong in hand-made recordings and in simulated flights, with its time, and finds nothing in good ones."""
import os, pathlib, re, struct, subprocess, sys, tempfile

elf, abstractx, port = sys.argv[1:]
sys.path.insert(0, abstractx + "/tools/visualizer")
import event_streams, runtime_stats

SCRIPT = pathlib.Path(__file__).resolve().parent.parent / "tools/find_problems.py"
PID, GYRO = 0xA0000001, 0xA0000002       # src/profile.hpp: 0xA0000000 + INAV's task number
START = 5_000_000                        # us: what the clock shows when a hand-made recording begins
failed = 0


def find(path, checkout=abstractx):
    """Runs the script: exit code, [(time, text, value)] and everything it printed."""
    r = subprocess.run([sys.executable, str(SCRIPT), str(path), checkout], capture_output=True, text=True, timeout=60)
    lines = re.findall(r"^ *(-?[\d.]+) s  (.*?): (.*), limit \d+ .*$", r.stdout, re.M)
    return r.returncode, [(float(t), what, float(re.search(r"\d+", value)[0])) for t, what, value in lines], r.stdout + r.stderr


def expect(name, path, code, *problems, says="", checkout=abstractx):
    """problems: (time, how far off it may be, start of the text, lowest value, highest value). All of them and no other."""
    global failed
    got_code, got, text = find(path, checkout)
    ok = got_code == code and len(got) == len(problems) and says in text and "Traceback" not in text
    for (t, off, what, low, high), g in zip(problems, got):
        ok = ok and abs(g[0] - t) <= off and g[1].startswith(what) and low <= g[2] <= high
    print("ok    " if ok else "FAILED", name, "->", got_code, got)
    if not ok:
        failed += 1
        print("  wanted:", code, problems, says, "\n" + text)
    return got


def status(us, missing, old, rows):
    """A status report with the packet counters, as src/profile.cpp fills it. rows: False: without them, as from an older program."""
    report = dict.fromkeys(("cycles", "idle_cycles", "steps", "pool_used", "pool_high_water", "pool_capacity", "dropped_resumes", "queue_depth",
                            "queue_capacity", "trace_discarded"), 0)
    counters = [{"name": n, "id": i, "events": 9, "cycles": 0, "errors": e} for i, (n, e) in enumerate((("IMU", missing), ("GPS", 0), ("REFUSED", old)))]
    return runtime_stats.encode({**report, "timestamp_us": us, "cycle_hz": 1_000_000_000, "tasks": [], "drivers": counters if rows else []})


def recording(late=None, long=None, dropped=(), refused=(), without=(), missing=(0, 0, 0, 0), old=(0, 0, 0, 0), reports=True, rows=True, speed=1, behind=0, no_imu=()):
    """The packets of a good recording on the real clock: 2 s, a packet each 10 ms, an IMU packet each 250 us, a control step on every
    second one, a status report at 0.26, 0.76, 1.26 and 1.76 s. late: (step, us), all later runs move too. long: (step, us).
    dropped, refused: {packet: count until then}. without: packets left out. missing, old: the counters in the four reports.
    speed: of the program's clock, as in the simulator. behind: us after which the packets were written.
    no_imu: steps without IMU packets, only task 3 runs."""
    out, spans, now, lost, no_room = [], [], START, 0, 0
    for i in range(4000):
        if late and i == late[0]: now += late[1]
        for after, task, us in ((0, GYRO, 20), (250, GYRO, 20), (270, PID, long[1] if long and i == long[0] else 100)):
            if i in no_imu: task = 0xA0000003
            spans.append({"start": (now + after) * 1000, "duration": us * 1000, "id": task, "kind": event_streams.KIND_RESUME})
        now += 500
        if i % 20 == 19:
            n = len(out)
            lost, no_room = dict(dropped).get(n, lost), dict(refused).get(n, no_room)
            written = now + behind
            us = START + (written - START) * speed
            p = bytearray(event_streams.encode_timeline(spans, 1_000_000_000, written * 1000, lost, us))
            struct.pack_into("<I", p, 32, no_room)               # events_discarded in the packet header
            if reports and n % 50 == 25:
                p += status(us, missing[n // 50], old[n // 50], rows)
                struct.pack_into("<I", p, len(p) - len(status(0, 0, 0, rows)) + 32, no_room)
            out.append(bytes(p) if n not in without else b"")
            spans = []
    return out


def hand_made(d):
    f = d / "made.ctf"
    def expect_made(name, packets, *problems, says=""):
        f.write_bytes(b"".join(packets))
        expect(name, f, 1 if problems else 0, *problems, says=says)

    good = recording()
    expect_made("good recording", good, says="Looked at: control steps, length of each task run, missing IMU packets, refused packets, gaps")
    expect_made("step 2.5 ms after the last", recording(late=(2000, 2000)), (1.0025, 0.001, "control step late", 2499, 2501))
    expect_made("step 900 us after the last", recording(late=(2000, 400)))
    expect_made("no step for 40.5 ms", recording(late=(2000, 40_000)), (1.0, 0.001, "no control step after", 40, 41))
    expect_made("task of 400 us", recording(long=(1000, 400)), (0.5003, 0.001, "INAV task 1 ran too long", 400, 400))
    expect_made("two problems, by time", recording(long=(200, 400), late=(3900, 1000)), (0.1003, 0.001, "INAV task 1 ran too long", 400, 400),
                (1.951, 0.001, "control step late", 1499, 1501))
    expect_made("7 records lost", recording(dropped=[(100, 7)]), (1.01, 0.001, "trace records lost", 7, 7), says="control steps next to missing records")
    expect_made("lost twice, 3 and 2", recording(dropped=[(20, 3), (180, 5)]), (0.21, 0.001, "trace records lost", 3, 3), (1.81, 0.001, "trace records lost", 2, 2))
    expect_made("2 packets had no room", recording(refused=[(120, 2)]), (1.21, 0.001, "recording had no room", 2, 2))
    expect_made("200 ms missing", recording(without=range(100, 120)), (0.9998, 0.001, "no control step after", 200, 201), (0.9999, 0.001, "gap in the recording", 199, 201))

    expect_made("simulated, good", recording(speed=3), says="Looked at: control steps, missing IMU packets")
    expect_made("simulated, no step for 120 ms", recording(speed=3, no_imu=range(2000, 2080)), (START / 1e6 + 3, 0.04, "no control step after", 60, 122))
    expect_made("simulated, written 0.3 s late", recording(speed=3, no_imu=range(2000, 2080), behind=300_000), (START / 1e6 + 3, 0.04, "no control step after", 60, 122))
    expect_made("5 IMU packets missing", recording(missing=(0, 0, 5, 5)), (0.76, 0.001, "IMU packets missing, between the reports at 0.760 and 1.260 s", 5, 5))
    expect_made("missing in two reports", recording(missing=(0, 2, 5, 5)), (0.26, 0.001, "IMU packets missing, between the reports at 0.260 and 1.260 s", 5, 5))
    expect_made("3 refused before the first report", recording(old=(3, 3, 3, 3)), (0.26, 0.001, "packets refused as old or unknown, before the report at 0.260 s", 3, 3))
    for name, packets in (("reports without counters", recording(rows=False)), ("no reports", recording(reports=False))):
        expect_made(name, packets, says="NOT JUDGED: IMU packets missing, packets refused as old or unknown. The recording has no such counters")
        expect_made(name + ", what it looked at", packets, says="Looked at: control steps, length of each task run, gaps")

    whole = b"".join(good)
    expect_made("file cut off", [whole[:-100]], (1.99, 0.001, "file ends inside a packet", 900, 1100))
    size = len(good[0])
    expect_made("damaged in the middle", [*good[:100], b"\xff" * size, *good[101:]], (1.0, 0.001, "unreadable part", size, size))
    for name, content in (("empty file", b""), ("no recording", b"not a recording\n" * 100), ("only the start of a packet", whole[:60])):
        f.write_bytes(content)
        expect(name, f, 2, says="not readable")
    expect("no such file", d / "nothing.ctf", 2, says="not readable")
    f.write_bytes(whole)
    expect("no AbstractX there", f, 2, says="not readable", checkout=str(d))


def complete(f):
    """Looked at without the script: every packet had room, and no record was lost."""
    data, off = f.read_bytes(), 0
    while off < len(data):
        size, no_room = struct.unpack_from("<I", data, off + 12)[0] // 8, struct.unpack_from("<I", data, off + 32)[0]
        t = event_streams.decode_timeline(data[off:off + size])
        if no_room or (t and t["dropped"]): return False
        off += size
    return True


def fly(d, scenario, tcp):
    """Flies it and gives the recording and the simulated time at which position hold was reached.
    A PC that is busy with other things really loses records, which is not what is tested here: up to three tries."""
    f = d / (scenario + ".ctf")
    env = dict(os.environ, INAV_SIM=scenario, INAV_TRACE=str(f))
    for _ in range(3):
        (d / "eeprom.bin").unlink(missing_ok=True)
        r = subprocess.run([elf, f"--path={d}/eeprom.bin", f"--tcpbaseport={tcp}"], env=env, capture_output=True, text=True, timeout=60)
        held = re.search(r"^\[ *([\d.]+) s\] position hold ", r.stdout, re.M)
        if r.returncode or not held: sys.exit(f"FAILED: the flight {scenario} itself\n{r.stdout[-1500:]}")
        if "not all of it could be written" not in r.stdout and complete(f): return f, float(held[1])
        print(f"flight {scenario}: this PC was too busy to record all of it, once more")
    sys.exit(f"FAILED: no complete recording of the flight {scenario} in three tries, the script was not tested with it")


def flights(d):
    global failed
    f, _ = fly(d, "hover", int(port))
    expect("flight hover", f, 0, says="Looked at: control steps, missing IMU packets, refused packets, gaps")
    f.unlink()

    f, t = fly(d, "stall", int(port) + 2)
    stalls = []
    for ms in (2, 5, 10, 15):                                   # as in sim/flights_link.cpp: wait 2 s and 0.1 s, stall, wait 0.02 s
        t += 2.1 + ms / 1000
        stalls.append((t, 0.05, "control step late, packets had to wait", 4 * ms, 4 * ms + 2))     # 4 IMU packets each ms
        t += 0.02
    expect("flight stall", f, 1, *stalls)
    f.unlink()

    # The counters come about once a second, so a loss is listed from the report before it.
    f, t = fly(d, "imu_loss", int(port) + 4)
    expect("flight imu_loss", f, 1, (t - 0.55, 0.6, "IMU packets missing", 1000, 1000), (t, 0.05, "no control step after", 240, 260))
    f.unlink()
    for n, (scenario, what, count, lasts) in enumerate((("imu_dropped", "IMU packets missing", 400, 5), ("bad_packets", "packets refused as old or unknown", 200, 2))):
        f, t = fly(d, scenario, int(port) + 6 + 2 * n)
        got = expect(f"flight {scenario}", f, 1, (t - 0.55, 0.6, what, count, count))
        f.unlink()
        until = float(re.search(r"([\d.]+) s$", got[0][1])[1]) if got else 0
        if not t + lasts - 0.05 <= until <= t + lasts + 1.1:
            failed += 1
            print(f"FAILED {scenario}: it lasted until {t + lasts:.2f} s, the script says {until} s")


with tempfile.TemporaryDirectory() as tmp:
    hand_made(pathlib.Path(tmp))
    flights(pathlib.Path(tmp))
print(f"{failed} FAILED" if failed else "all passed")
sys.exit(1 if failed else 0)
