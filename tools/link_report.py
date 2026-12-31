#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# @impl [SPEC-IR-39] docs/SPECIFICATION.md
"""link_report.py <recording>
Both ends of every link, from a recording (INAV_TRACE): what the E902 sent and INAV took, INAV's motor commands at the E902, E902 and FPGA.
Exit code 0: nothing lost, 1: packets lost or damaged, 2: no report in it (no E902, or a program from before)."""
import pathlib, struct, sys
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
from recording import HEADER, packets

STREAM, MARK = 65, 0x314B4E4C                               # src/profile.hpp, src/link_counts.hpp
KINDS = ("imu", "gps", "compass", "rc", "battery", "held")   # board/packet_layout.hpp: Kind, FromLinux, Fpga
E902 = ("taken", "last_number", "missing", "renumbered", "not_motors", "refused", "worst_us")
FPGA = ("sent", "not_sent", "no_room", "bus_errors", "fpga_errors", "received", "bad_crc", "no_status", "no_answer")
WORDS = 4 + 3 * len(KINDS) + len(E902) + len(FPGA)


def decode(packet):
    """One packet -> the report in it, or None. Counts run from the first page of counts this flight program took from the E902;
    `motors_given` and `last_number` are command numbers, `worst_us` is the newest second's."""
    if len(packet) != HEADER + 4 * (1 + WORDS) or packet[4] != STREAM: return None
    mark, *w = struct.unpack_from(f"<{1 + WORDS}I", packet, HEADER)
    if mark != MARK: return None
    k = len(KINDS)
    return {"pages": w[0], "e902_restarts": w[1], "sent": dict(zip(KINDS, w[2:])), "arrived": dict(zip(KINDS, w[2 + k:])), "lost": dict(zip(KINDS, w[2 + 2 * k:])),
            "extra": w[2 + 3 * k], "motors_given": w[3 + 3 * k], "e902": dict(zip(E902, w[4 + 3 * k:])), "fpga": dict(zip(FPGA, w[4 + 3 * k + len(E902):]))}


def lost(r):
    """{what: how many} of everything that says a packet was lost, damaged or one too many. Empty: none."""
    found = {f"E902 to INAV, {k}": n for k, n in r["lost"].items()} | {"E902 to INAV, more arrived than sent": r["extra"], "INAV to E902, motor commands": r["e902"]["missing"]}
    found |= {f"E902 to FPGA, {k}": r["fpga"][k] for k in ("not_sent", "no_room", "bus_errors", "fpga_errors")} | {f"FPGA to E902, {k}": r["fpga"][k] for k in ("bad_crc", "no_status", "no_answer")}
    return {k: n for k, n in found.items() if n}


def main():
    reports = [r for p in packets(pathlib.Path(sys.argv[1]).read_bytes()) if (r := decode(p))]
    if not reports or reports[-1]["pages"] == 0:
        print("no counts from the E902 in this recording")
        return 2
    r = reports[-1]
    print(f"{r['pages']} comparisons, the E902 started again {r['e902_restarts']} times")
    print(f"{'E902 to INAV':14}{'sent':>10}{'arrived':>10}{'lost':>8}")
    for k in KINDS: print(f"  {k:12}{r['sent'][k]:10}{r['arrived'][k]:10}{r['lost'][k]:8}")
    e, f = r["e902"], r["fpga"]
    print(f"INAV to E902: INAV's newest motor command is number {r['motors_given']}; since the first page the E902 took {e['taken']}, {e['missing']} missing, {e['refused']} refused by it, numbers began again {e['renumbered']} times")
    print(f"E902 to FPGA: {f['sent']} sent, {f['not_sent']} not sent, {f['no_room']} found the queue full, {f['bus_errors']} SPI errors, {f['fpga_errors']} refused by the FPGA")
    print(f"FPGA to E902: {f['received']} received, {f['bad_crc']} with a wrong checksum, {f['no_status']} times no status, {f['no_answer']} rounds without all answers")
    print(f"IMU sample to motor command at the E902, worst in each second: {max(x['e902']['worst_us'] for x in reports)} us at most")
    for what, n in lost(r).items(): print(f"LOST  {what}: {n}")
    return 1 if lost(r) else 0


if __name__ == "__main__":
    sys.exit(main())
