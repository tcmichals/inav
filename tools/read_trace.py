#!/usr/bin/env python3
"""read_trace.py <trace.ctf> <AbstractX checkout>: time of each INAV task and of IMU packet to motor command."""
import collections, pathlib, struct, sys
data = pathlib.Path(sys.argv[1]).read_bytes()
sys.path.insert(0, sys.argv[2] + "/tools/visualizer")
import event_streams, runtime_stats
spans, dropped, status, bad, off = collections.defaultdict(list), 0, None, 0, 0
IMU_TO_MOTOR, INAV_TASK = 0xB0000001, 0xA000   # src/profile.hpp; a task id has the task number in its low 16 bits
MAGIC = struct.pack("<I", event_streams.CTF_MAGIC)
while (off := data.find(MAGIC, off)) >= 0 and off + 40 <= len(data):
    size = struct.unpack_from("<I", data, off + 12)[0] // 8   # content size: also right for traces from before 2026-12-27, whose packet size was wrong
    if size < 40: off += 4; bad += 1; continue
    packet = data[off:off + size]; off += size
    if (t := event_streams.decode_timeline(packet)):
        dropped = t["dropped"]
        for s in t["spans"]:
            # Exact ids: AbstractX names its own coroutines by address, which can start with A or B too.
            if s["id"] == IMU_TO_MOTOR or s["id"] >> 16 == INAV_TASK: spans[s["id"]].append(s["duration"] / 1000)
    status = runtime_stats.decode(packet) or status
names = {}
if (f := pathlib.Path(sys.argv[1] + ".names")).exists():
    names = {int(n): t for n, t in (l.split(" ", 1) for l in f.read_text().splitlines())}
print(f"{'':28}{'runs':>9}{'typical us':>12}{'99 % us':>10}{'worst us':>10}{'total ms':>10}")
for i, v in sorted(spans.items(), key=lambda x: -sum(x[1])):
    v.sort()
    label = "IMU packet to motor command" if i == IMU_TO_MOTOR else names.get(i & 0xFFFF, f"INAV task {i & 0xFFFF}")
    print(f"{label:28}{len(v):9}{v[len(v) // 2]:12.1f}{v[int(len(v) * .99)]:10.1f}{v[-1]:10.1f}{sum(v) / 1000:10.1f}")
if (i := spans.get(IMU_TO_MOTOR)):
    print("IMU to motor, runs per time:", ", ".join(f"{n} us: {sum(n <= x < 2 * n for x in i)}" for n in (1, 2, 4, 8, 16, 32, 64, 128, 256, 512, 1024, 2048, 4096)))
print(f"spans lost: {dropped}, unreadable packets: {bad}")
if status:
    print("packets:", ", ".join(f"{d['name']} {d['events']} (errors {d['errors']})" for d in status["drivers"]))
    print("coroutines:", ", ".join(f"{t['name']} {t['resumes']} runs, {t['run_cycles'] / 1e6:.0f} ms" for t in status["tasks"]))
sys.exit(0 if spans else 1)
