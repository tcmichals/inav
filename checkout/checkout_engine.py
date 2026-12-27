# SPDX-License-Identifier: GPL-3.0-or-later
# @impl [SPEC-IR-19] docs/SPECIFICATION.md: steps that decide by themselves; every result says where it ran
"""The steps of the guided checkout, one after the other, without a screen. Knows nothing about INAV."""
import dataclasses, datetime, json, pathlib, subprocess, threading, time

SIMULATOR, BOARD_SIMULATED, BOARD_REAL = "simulator", "board with simulated sensors", "board with real sensors"
PASSED, FAILED, NOT_POSSIBLE = "passed", "failed", "not possible yet"


class NotPossible(Exception):
    """Raised by a check when the program does not send what the check needs."""


@dataclasses.dataclass(frozen=True)
class Step:
    name: str
    row: str            # in flight/docs/FLIGHT_READY.md
    instruction: str    # what the user does
    seconds: float      # no result after this time: failed
    limit: str          # what is judged, and which document says so
    check: object       # check(program) -> (measured values, what is wrong or "", note)
    proposal: str = ""  # a limit nobody has agreed to: shown, never judged


@dataclasses.dataclass(frozen=True)
class Result:
    step: str
    row: str
    place: str
    state: str
    reason: str
    limit: str
    proposal: str
    measured: dict
    seconds: float

    @property
    def counts_for_board(self):
        return self.state == PASSED and self.place == BOARD_REAL


def run_step(step, program):
    """`program` has .place (one of the three above) and .stop()."""
    if program.place not in (SIMULATOR, BOARD_SIMULATED, BOARD_REAL):
        raise ValueError(f"unknown place: {program.place}")
    out = [FAILED, f"no result within {step.seconds:g} s", {}]

    def work():
        try:
            measured, wrong, note = step.check(program)
            if not measured: wrong = wrong or "nothing was measured"
            answer = [FAILED if wrong else PASSED, wrong or note, measured]
        except NotPossible as e: answer = [NOT_POSSIBLE, str(e), {}]
        except (Exception, SystemExit) as e: answer = [FAILED, f"{type(e).__name__}: {e}", {}]
        if not late.is_set(): out[:] = answer

    late, start = threading.Event(), time.monotonic()
    thread = threading.Thread(target=work, daemon=True)
    thread.start()
    thread.join(step.seconds)
    if thread.is_alive():
        late.set()
        program.stop()          # ends what the check waits for
        thread.join(5)
    state, reason, measured = list(out)
    return Result(step.name, step.row, program.place, state, reason, step.limit, step.proposal, measured, round(time.monotonic() - start, 2))


def source(folder):
    git = lambda *a: subprocess.run(["git", "-C", str(folder), *a], capture_output=True, text=True).stdout.strip()
    return {"commit": git("rev-parse", "HEAD"), "changed_files": len(git("status", "--porcelain").splitlines())}


def save(file, results, program, folders):
    """One run as JSON. `program.about()` says which program it was; `folders`: name -> git checkout."""
    data = {"date": datetime.datetime.now().astimezone().isoformat(timespec="seconds"), "place": program.place, "program": program.about(),
            "source_folders_now": {name: source(f) for name, f in folders.items()},
            "results": [dict(dataclasses.asdict(r), counts_for_board=r.counts_for_board) for r in results]}
    file = pathlib.Path(file)
    file.parent.mkdir(parents=True, exist_ok=True)
    file.write_text(json.dumps(data, indent=1) + "\n")
    return file
