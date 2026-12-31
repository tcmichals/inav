# SPDX-License-Identifier: GPL-3.0-or-later
"""The packets of a recording or of the stream (INAV_TRACE), for the scripts in this folder."""
import struct

MAGIC, HEADER = struct.pack("<I", 0xC1FC1FC1), 40          # AbstractX's packet header: magic, stream number at byte 4, ..., size in bits at byte 12


def packets(data):
    """Each whole packet in `data`, header included. What is no packet is passed over."""
    at = 0
    while (at := data.find(MAGIC, at)) >= 0 and at + HEADER <= len(data):
        size = struct.unpack_from("<I", data, at + 12)[0] // 8
        if size < HEADER or at + size > len(data): at += 4; continue
        yield data[at:at + size]
        at += size
