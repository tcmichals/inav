#!/usr/bin/env python3
# @verifies [SPEC-IR-23] docs/SPECIFICATION.md
"""blackbox_same.py <SITL.elf> <tcp base port>
One flight, written twice: by INAV into its own file, and into the recording. The log taken out of the recording is byte for byte INAV's."""
import os, pathlib, shutil, subprocess, sys, tempfile

elf, port = pathlib.Path(sys.argv[1]).resolve(), sys.argv[2]
get = pathlib.Path(__file__).resolve().parent.parent / "tools/get_blackbox.py"


def take_out(recording, folder):
    r = subprocess.run([sys.executable, get, recording, folder], capture_output=True, text=True)
    print("  " + r.stdout.strip().replace("\n", "\n  "))
    return r


with tempfile.TemporaryDirectory() as d:
    d = pathlib.Path(d)
    env = dict(os.environ, INAV_SIM="rth", INAV_TRACE=str(d / "r.ctf"), INAV_SIM_BLACKBOX_BOTH="1")
    r = subprocess.run([elf, f"--path={d}/eeprom.bin", f"--tcpbaseport={port}"], env=env, cwd=d, capture_output=True, text=True, timeout=60)
    if r.returncode: sys.exit("FAILED: the flight\n" + r.stdout[-600:])
    own = list(d.glob("*.TXT"))
    if len(own) != 1: sys.exit(f"FAILED: INAV wrote {len(own)} files of its own")
    (d / "out").mkdir()
    if take_out(d / "r.ctf", d / "out").returncode: sys.exit("FAILED: the log in the recording is not complete")
    ours, inavs = (d / "out/r_1.TXT").read_bytes(), own[0].read_bytes()
    print(f"INAV's own file {len(inavs)} bytes, from the recording {len(ours)} bytes")
    if len(inavs) < 100_000 or not inavs.startswith(b"H Product:Blackbox"): sys.exit("FAILED: this is no log of a flight")
    if ours != inavs: sys.exit("FAILED: they differ")

    if b"End of log" not in ours[-60:]: sys.exit("FAILED: no end mark, although the aircraft landed and was disarmed")

    print("three armings, three logs:")
    r = subprocess.run([elf, f"--path={d}/eeprom2.bin", f"--tcpbaseport={int(port) + 2}"], cwd=d, capture_output=True, text=True, timeout=60,
                       env=dict(os.environ, INAV_SIM="switched_off", INAV_TRACE=str(d / "three.ctf")))
    if r.returncode: sys.exit("FAILED: the flight\n" + r.stdout[-600:])
    if take_out(d / "three.ctf", d / "out").returncode or len(list((d / "out").glob("three_*.TXT"))) != 3: sys.exit("FAILED")
    for log in (d / "out").glob("three_*.TXT"):
        if b"End of log" not in log.read_bytes()[-60:]: sys.exit(f"FAILED: {log.name} has no end mark")

    print("a recording with a hole:")               # the script must see it
    data = bytearray((d / "r.ctf").read_bytes())
    at, seen = 0, 0
    while seen < 20:                                # the 20th blackbox packet becomes one of another kind
        at = data.index(b"\xc1\x1f\xfc\xc1", at + 1)
        seen += data[at + 4] == 64
    data[at + 4] = 99
    (d / "hole.ctf").write_bytes(data)
    r = take_out(d / "hole.ctf", d / "out")
    if r.returncode != 1 or "bytes missing at" not in r.stdout: sys.exit("FAILED: the hole was not reported")

    if decode := shutil.which("blackbox_decode"):   # only where INAV's blackbox-tools are installed
        r = subprocess.run([decode, "--stdout", d / "out/r_1.TXT"], capture_output=True, text=True)
        print("blackbox_decode:", r.returncode, len(r.stdout.splitlines()), "lines")
        if r.returncode or len(r.stdout.splitlines()) < 1000: sys.exit("FAILED: INAV's decoder can not read it")
