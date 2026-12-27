#!/usr/bin/env python3
# @impl [SPEC-IR-23] docs/SPECIFICATION.md
"""get_blackbox.py <recording> <folder>
Takes INAV's blackbox logs out of a recording (INAV_TRACE), one file for each arming: <recording>_<number>.TXT, for INAV's Blackbox Explorer.
The bytes are INAV's own, unchanged. Exit code 0: complete, 1: parts are missing (said where), 2: no blackbox in it."""
import pathlib, struct, sys

MAGIC, HEADER = struct.pack("<I", 0xC1FC1FC1), 40          # AbstractX's packet header: magic, stream number, ..., size in bits at byte 12
STREAM, PART = 64, struct.Struct("<HHI")                   # src/profile.cpp: log number, bytes, offset in the log


def logs(data):
    """-> {log number: {offset: bytes}}"""
    found, at = {}, 0
    while (at := data.find(MAGIC, at)) >= 0 and at + HEADER <= len(data):
        size = struct.unpack_from("<I", data, at + 12)[0] // 8
        if size < HEADER or at + size > len(data): at += 4; continue
        if data[at + 4] == STREAM and size >= HEADER + PART.size:
            number, count, offset = PART.unpack_from(data, at + HEADER)
            begin = at + HEADER + PART.size
            if begin + count == at + size: found.setdefault(number, {})[offset] = data[begin:begin + count]
        at += size
    return found


def main():
    source, folder = pathlib.Path(sys.argv[1]), pathlib.Path(sys.argv[2])
    found, missing = logs(source.read_bytes()), 0
    for number, parts in sorted(found.items()):
        out, end = bytearray(), 0
        for offset, part in sorted(parts.items()):
            if offset != end:
                print(f"  log {number}: {offset - end} bytes missing at {end}")
                missing += offset - end
            out += part
            end = offset + len(part)
        if b"End of log" not in out[-60:]: print(f"  log {number}: ends without INAV's end mark (the program or the recording stopped before)")
        name = folder / f"{source.stem}_{number}.TXT"
        name.write_bytes(out)
        print(f"{name.name}: {len(out)} bytes, {missing} missing in all so far")
    if not found: print("no blackbox in this recording")
    return 2 if not found else 1 if missing else 0


if __name__ == "__main__":
    sys.exit(main())
