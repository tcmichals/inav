# SPDX-License-Identifier: GPL-3.0-or-later
"""Shared by the tests in this folder: one result line for each check, and the checksum of an MSP message."""
bad = 0


def check(ok, what, value=""):
    global bad
    bad += not ok
    print(f"  {'ok  ' if ok else 'FAIL'} {what} {value}".rstrip(), flush=True)


def failed():
    return bad != 0


def crc8(data):
    c = 0
    for b in data:
        c ^= b
        for _ in range(8): c = (c << 1 ^ 0xD5 if c & 0x80 else c << 1) & 0xFF
    return c
