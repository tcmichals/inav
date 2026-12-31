#!/usr/bin/env python3
# @verifies [SPEC-IR-39] [SPEC-IR-18] docs/SPECIFICATION.md
"""link_report_test.py <SITL.elf> <AbstractX> <tcp base port>
The counts of both ends in a recording file, read by tools/link_report.py: the numbers the flight printed itself, nothing lost in a good flight
through the E902's program, every fault of the flight with faults, and no report at all without the E902."""
import os, pathlib, re, subprocess, sys, tempfile

elf, abstractx, port = sys.argv[1:]
tools = pathlib.Path(__file__).parent.parent / "tools"
sys.path.insert(0, str(tools))
import link_report, recording

def fail(text): sys.exit(f"FAILED: {text}")

FAULTS = {"E902 to INAV, imu": 5, "E902 to INAV, compass": 3, "E902 to INAV, gps": 2, "E902 to INAV, rc": 2, "E902 to INAV, battery": 1,
          "INAV to E902, motor commands": 6, "E902 to FPGA, fpga_errors": 3, "FPGA to E902, bad_crc": 2, "FPGA to E902, no_answer": 2}
for n, (scenario, board, code, lost) in enumerate((("hover", True, 0, {}), ("link_faults", True, 1, FAULTS), ("hover", False, 2, None))):
    with tempfile.TemporaryDirectory() as d:
        env = dict(os.environ, INAV_SIM=scenario, INAV_TRACE=d + "/t.ctf") | ({"INAV_SIM_BOARD": "1"} if board else {})
        r = subprocess.run([elf, f"--path={d}/eeprom.bin", f"--tcpbaseport={int(port) + 10 * n}"], env=env, capture_output=True, text=True, timeout=100)
        if r.returncode: fail(f"the flight {scenario}\n{r.stdout[-800:]}")
        out = subprocess.run([sys.executable, tools / "link_report.py", d + "/t.ctf"], capture_output=True, text=True)
        rows = subprocess.run([sys.executable, tools / "read_trace.py", d + "/t.ctf", abstractx], capture_output=True, text=True).stdout
        reports = [x for p in recording.packets(pathlib.Path(d, "t.ctf").read_bytes()) if (x := link_report.decode(p))]
    print(f"{scenario}{' through the E902' if board else ''}: link_report.py ended with {out.returncode}\n{out.stdout}")
    if out.returncode != code: fail(f"link_report.py must end with {code}")
    if not board:
        if reports: fail("a report of the links without an E902")
        continue
    got = reports[-1]
    if link_report.lost(got) != lost: fail(f"lost must be {lost}, the recording says {link_report.lost(got)}")
    if any(f"LOST  {k}: {v}" not in out.stdout for k, v in lost.items()): fail("link_report.py does not print every loss")
    # The flight printed the same counts itself: the order of the words in the recording is the one this script reads.
    said = re.search(r"links: E902 to INAV sent ((?:\d+ ){6})arrived ((?:\d+ ){6}).*extra (\d+); INAV to E902 given (\d+) taken (\d+) missing (\d+); to FPGA sent (\d+) not sent (\d+) refused by it (\d+), "
                     r"from FPGA received (\d+) bad (\d+), rounds without answer (\d+)", r.stdout)
    if not said: fail("the flight did not print its links")
    sent, arrived, *rest = said.groups()
    want = [int(x) for x in sent.split() + arrived.split() + rest]
    e, f = got["e902"], got["fpga"]
    have = [got["sent"][k] for k in link_report.KINDS] + [got["arrived"][k] for k in link_report.KINDS] + [got["extra"], got["motors_given"], e["taken"], e["missing"], f["sent"], f["not_sent"],
                                                                                                          f["fpga_errors"], f["received"], f["bad_crc"], f["no_answer"]]
    if have != want or got["sent"]["imu"] < 100000: fail(f"the recording says {have}, the flight printed {want}")
    # The status report's rows ([SPEC-IR-18]): lost compass, GPS and RC packets and missing motor commands are their errors now.
    errors = {k: int(x) for k, x in re.findall(r"(\w+) \d+ \(errors (\d+)\)", rows)}
    want = {"COMPASS": got["lost"]["compass"], "GPS": got["lost"]["gps"], "RC": got["lost"]["rc"], "MOTORS": e["missing"]}
    if {k: errors.get(k) for k in want} != want: fail(f"the status report's errors are {errors}, they must be {want}")
print("passed")
