#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# @impl [SPEC-IR-19] docs/SPECIFICATION.md: the checkout without a screen, saved with date, commit and values
"""Runs the checkout steps against the flight program on this PC and saves the result as JSON.
Exit code 0: all passed, 1: a step failed, 3: none failed, but a step is not possible yet."""
import argparse, pathlib, sys, time
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
from checkout_engine import FAILED, NOT_POSSIBLE, run_step, save
from checkout_steps import ABSTRACTX, ROOT, STEPS, LocalProgram

FOLDERS = {"inav-real": ROOT, "AbstractX": ABSTRACTX}
PROGRAM = ROOT / "build/inav/bin/SITL.elf"

def default_file():
    return ROOT / "build/checkout" / time.strftime("%Y-%m-%d_%H%M%S.json")

def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--program", default=PROGRAM, type=pathlib.Path)
    p.add_argument("--tcp-port", default=25000, type=int)
    p.add_argument("--udp-port", default=25300, type=int)
    p.add_argument("--step", choices=[s.name for s in STEPS], help="only this one")
    p.add_argument("--save", type=pathlib.Path, help="default: build/checkout/<date>.json")
    a = p.parse_args()
    program = LocalProgram(a.program, a.tcp_port, a.udp_port)
    print(f"Runs on: {program.place}. This is no proof for the board.")
    results = []
    for step in STEPS:
        if a.step not in (None, step.name): continue
        print(f"\n{step.name} (row {step.row})\n  {step.instruction}", flush=True)
        r = run_step(step, program)
        results.append(r)
        print(f"  {r.state.upper()}: {r.reason}\n  limit: {r.limit}" + (f"\n  proposed limit, not agreed, not judged: {r.proposal}" if r.proposal else ""))
    print("\nsaved:", save(a.save or default_file(), results, program, FOLDERS))
    states = {r.state for r in results}
    return 1 if FAILED in states else 3 if NOT_POSSIBLE in states else 0

if __name__ == "__main__":
    sys.exit(main())
