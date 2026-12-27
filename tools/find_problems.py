#!/usr/bin/env python3
# @impl [SPEC-IR-20] docs/SPECIFICATION.md: the script that names the problems in a recording
"""find_problems.py <recording> <AbstractX checkout>
Lists the problems in a recording made with INAV_TRACE, by time. Exit code 0: none found, 1: problems, 2: not readable."""
import bisect, mmap, pathlib, struct, sys

# name: (limit, unit, where it comes from). A limit of 0 means: none allowed; such counts are added up.
# PROPOSAL = nobody agreed to it yet; agreed ones will be in flight/docs/FLIGHT_READY.md, row L6.
LIMITS = {
    "late":    (1000, "us", "PROPOSAL: two control periods of 500 us (IMU at 4 kHz, a step on every second packet, [SPEC-IR-03])"),
    "waiting": (4, "IMU packets", "PROPOSAL: the packets of two control steps ([SPEC-IR-03]: a step on every second packet)"),
    "no step": (20, "ms", "[SPEC-IR-11]: after 20 ms without new motor commands the FPGA stops the motors"),
    "long":    (250, "us", "PROPOSAL: time between two IMU packets at 4 kHz; a longer task makes the next one wait"),
    "gap":     (100, "ms", "PROPOSAL: INAV's tasks run thousands of times a second, so this is no pause between two of them"),
    "missing": (0, "packets", "[SPEC-FLIGHT-27]: lost packets are a problem; counted by the flight program ([SPEC-IR-15], [SPEC-IR-18])"),
    "old":     (0, "packets", "[SPEC-FLIGHT-27]: old packets are a problem; REFUSED counts old and unknown ones together ([SPEC-IR-18])"),
    "lost":    (0, "records", "[SPEC-FLIGHT-27]: lost trace records are a problem"),
    "refused": (0, "times", "[SPEC-FLIGHT-27]: as above; events_discarded also counts records that were written later"),
    "damaged": (0, "bytes", "[SPEC-FLIGHT-27]: as above"),
}
COUNTERS = {"IMU": ("missing", "IMU packets missing"), "REFUSED": ("old", "packets refused as old or unknown")}   # rows of the status report
NOT_IN_RECORDING = ("lost compass, GPS, RC and motor packets (nothing counts them); packets lost after the last status report;\n    faults INAV reported; attitude, sticks and motor values;\n"
                    "    anything on the E902 or FPGA; time a packet waited before INAV took it; records lost after the last packet of the file")
SAME_PROBLEM_S = 1.0          # the same problem again within this time is counted, not listed again
INAV_TASK = 0xA000            # src/profile.hpp; a task id has the task number in its low 16 bits
MAGIC = struct.pack("<I", 0xC1FC1FC1)


def packets(data):
    """Every whole packet; for a part that is none: its length as a number, negative if the file ends inside a packet."""
    off = 0
    while off < len(data):
        if data[off:off + 4] == MAGIC and off + 40 <= len(data):
            size = struct.unpack_from("<I", data, off + 12)[0] // 8
            if 40 <= size <= len(data) - off:
                yield data[off:off + size]
                off += size
                continue
        after = data.find(MAGIC, off + 1)
        if after < 0:
            yield (off - len(data)) if MAGIC.startswith(data[off:off + 4]) else (len(data) - off)
            return
        yield after - off
        off = after


class Problems:
    def __init__(self):
        self.all = []

    def check(self, name, time, what, value, note="", report=None):
        """Adds a problem if the value is over the limit of this name. report: it was counted at this time, and happened since `time`."""
        limit = LIMITS[name][0]
        if value <= limit: return
        for p in reversed(self.all):
            if p["what"] == what:
                if time - p["last"] > SAME_PROBLEM_S: break
                p["value"] = p["value"] + value if limit == 0 else max(p["value"], value)
                p["last"], p["times"], p["report"] = report or time, p["times"] + 1, report
                return
        self.all.append({"time": time, "last": report or time, "report": report, "first": time == report, "what": what, "value": value, "name": name, "times": 1, "note": note})

    def show(self):
        for p in sorted(self.all, key=lambda p: p["time"]):
            limit, unit, _ = LIMITS[p["name"]]
            if p["report"]: p["what"] += (", before the report at" if p["first"] else f", between the reports at {p['time']:.3f} and") + f" {p['report']:.3f} s"
            more = "" if p["times"] == 1 or p["report"] else f", {p['times']} times until {p['last']:.3f} s, " + ("sum" if limit == 0 else "worst") + " shown"
            print(f"{p['time']:10.3f} s  {p['what']}: {p['note']}{p['value']:.0f} {unit}, limit {limit} {unit}{more}")
        print("Limits broken:")
        for name in dict.fromkeys(p["name"] for p in self.all):
            print(f"    {LIMITS[name][0]} {LIMITS[name][1]}: {LIMITS[name][2]}")


def main(path, abstractx):
    sys.path.insert(0, abstractx + "/tools/visualizer")
    import event_streams, runtime_stats                # the decoders read_trace.py uses too
    with open(path, "rb") as f: data = mmap.mmap(f.fileno(), 0, access=mmap.ACCESS_READ)     # not all of a long flight in memory
    names, names_file = {}, pathlib.Path(path + ".names")
    if names_file.exists():
        names = {int(n): t.strip() for n, t in (line.split(" ", 1) for line in names_file.read_text().splitlines())}
    number = {t: n for n, t in names.items()}
    pid, gyro = number.get("INAV PID", 1), number.get("INAV GYRO", 2)     # without names: the order in INAV's cfTaskId_e

    # First look: is it a recording of INAV, and which clock drove the flight? A packet has the program's time in its header and the
    # real clock in the timeline header. In the simulator the two run at different speeds, and its scenario is one of the coroutines.
    first = last = None
    clock_real, clock_program = [], []                 # both clocks at each packet, to find the simulated time of a record
    simulated = inav = False
    for p in packets(data):
        if isinstance(p, int): continue
        if (t := event_streams.decode_timeline(p)) and t["cycle_hz"]:
            last = (struct.unpack_from("<Q", p, 16)[0], t["cycles_now"], t["cycle_hz"])
            clock_program.append(last[0]); clock_real.append(last[1])
            first = first or (*last, min((s["start"] for s in t["spans"]), default=t["cycles_now"]))
            inav = inav or any(s["id"] >> 16 == INAV_TASK for s in t["spans"])
        elif (s := runtime_stats.decode(p)):
            simulated = simulated or any(c["name"] == "scenario" for c in s["tasks"])
    if not inav:
        print("not readable: no run of an INAV task in this file")
        return 2
    hz = first[2]
    program_s, real_s = (last[0] - first[0]) / 1e6, (last[1] - first[1]) / hz
    simulated = simulated or abs(program_s - real_s) > 0.05 * max(program_s, real_s)

    found = Problems()
    holes = []                                         # [from, to] on the real clock: records are missing here
    steps = runs = waiting = not_judged = 0
    longest = (0, "")
    counted, report = {}, None                         # packet counters of the status report before, and its time
    step = end = None                                  # start of the control step before; end of the last record so far
    now, dropped, discarded, damaged = first[3], 0, 0, False                   # of the packet before

    def simulated_us(cycles):
        """The program's clock at the packets before and after this moment. Records can be written seconds late, so their own packet says little."""
        i = bisect.bisect_left(clock_real, cycles)
        return clock_program[max(i - 1, 0)], clock_program[min(i, len(clock_real) - 1)]

    def at(cycles): return simulated_us(cycles)[1] / 1e6 if simulated else (cycles - first[3]) / hz

    def ms_between(a, b):
        """In the simulator: at least so much."""
        return max(0, simulated_us(b)[0] - simulated_us(a)[1]) / 1000 if simulated else (b - a) * 1000 / hz

    at_least = "at least " if simulated else ""
    for p in packets(data):
        if isinstance(p, int):
            found.check("damaged", at(now), "file ends inside a packet, the end is missing" if p < 0 else "unreadable part of the file", abs(p))
            damaged = True
            continue
        t = event_streams.decode_timeline(p)
        if p[4] == event_streams.TIMELINE_STREAM and len(p) > 40 and not t:
            found.check("damaged", at(now), "unreadable part of the file", len(p))
            damaged = True
        refused = struct.unpack_from("<I", p, 32)[0]
        us = struct.unpack_from("<Q", p, 16)[0]
        found.check("refused", at(t["cycles_now"] if t else now), "recording had no room for a packet", refused - discarded)
        discarded = refused
        if not t:
            rows = {d["name"]: d["errors"] for d in (runtime_stats.decode(p) or {"drivers": []})["drivers"]}
            if "IMU" not in rows: continue
            time = us / 1e6 if simulated else (us - first[0]) / 1e6 + (first[1] - first[3]) / hz
            for row, (name, what) in COUNTERS.items():
                if row in rows: found.check(name, report or time, what, rows[row] - counted.get(row, 0), report=time)
            counted, report = rows, time
            continue
        before, now = now, t["cycles_now"]
        found.check("lost", at(now), "trace records lost", t["dropped"] - dropped)
        if t["dropped"] > dropped or damaged:
            if holes and holes[-1][1] >= before: holes[-1][1] = now
            else: holes.append([before, now])
        dropped, damaged = t["dropped"], False
        for s in t["spans"]:
            if end: found.check("gap", at(end), "gap in the recording, nothing from any task", ms_between(end, s["start"]), at_least)
            end = max(end or 0, s["start"] + s["duration"])
            if s["id"] >> 16 != INAV_TASK: continue
            task, start, took = s["id"] & 0xFFFF, s["start"], s["duration"] * 1e6 / hz
            name = names.get(task, f"INAV task {task}")
            runs += 1
            longest = max(longest, (took, name))
            if not simulated: found.check("long", at(start), f"{name} ran too long", took)
            if task == gyro: waiting += 1
            if task != pid: continue
            steps += 1
            if step and any(a < start and b > step for a, b in holes[-50:]):
                not_judged += 1                        # a step may be missing from the recording, not from the flight
            elif step:
                pause = ms_between(step, start)
                found.check("no step", at(step), "no control step after this time", pause, at_least)
                if simulated: found.check("waiting", at(start), "control step late, packets had to wait", waiting)
                elif pause <= LIMITS["no step"][0]: found.check("late", at(start), "control step late, time since the one before", pause * 1000)
            step, waiting = start, 0
    if step: found.check("no step", at(step), "last control step, none until the end of the recording", ms_between(step, end), at_least)

    print(f"{program_s:.1f} s recorded, {steps} control steps, {runs} runs of INAV tasks.")
    if simulated: print("Simulated flight: times are the simulator's, as in the flight's own output.")
    else: print(f"Times count from the first record; the program's clock was at {first[0] / 1e6 - (first[1] - first[3]) / hz:.3f} s then.")
    if not names: print("No .names file: task 1 taken as PID, task 2 as GYRO.")
    if steps == 0: print("NOT JUDGED: control steps, the recording has none.")
    if simulated:
        print("NOT JUDGED: how long tasks ran, and lateness in us. The simulated clock stands still while a task runs, and the real one shows\n"
              f"    this computer, not the aircraft's (longest: {longest[1]}, {longest[0]:.0f} us). Late steps are found from the IMU packets that waited.")
    uncounted = [what for row, (_, what) in COUNTERS.items() if row not in counted]
    if uncounted: print(f"NOT JUDGED: {', '.join(uncounted)}. The recording has no such counters (an older program, or too short), so some may be lost.")
    if report: print(f"Packets were counted until the last status report at {report:.3f} s.")
    if not_judged: print(f"NOT JUDGED: {not_judged} control steps next to missing records.")
    if found.all:
        print(f"{len(found.all)} problems:")
        found.show()
    else:
        print("No problem found. Looked at: control steps, " + ("" if simulated else "length of each task run, ")
              + ("" if uncounted else "missing IMU packets, refused packets, ") + "gaps, lost records, damaged parts.")
    print("This recording can not show: " + NOT_IN_RECORDING + ".")
    return 1 if found.all else 0


if __name__ == "__main__":
    if len(sys.argv) != 3:
        print(__doc__)
        sys.exit(2)
    try:
        sys.exit(main(*sys.argv[1:]))
    except (OSError, ImportError, ValueError, struct.error) as e:
        print(f"not readable: {e}")
        sys.exit(2)
