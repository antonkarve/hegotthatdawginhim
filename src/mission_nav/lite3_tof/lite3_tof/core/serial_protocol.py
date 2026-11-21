"""
ESP32 ToF serial frames (PLAN_P4_MISSION_NAV.md, decisions P4-D2 and P4-D3).

Frame, little-endian:
    'T' 'F' | version u8 | seq u16 | n u8 | n x distance u16 (mm, 0 = none)
    | n x target status u8 | crc16 u16
CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF) over version .. last status
byte. Must match firmware/esp32_tof/esp32_tof.ino.

ROS-free. FrameParser takes arbitrary chunks of bytes, resynchronises on the
magic after garbage or a lost byte, and drops frames whose length or CRC is
wrong.
"""

import math
import struct
from dataclasses import dataclass
from typing import List, Sequence

MAGIC = b'TF'
VERSION = 1
HEADER = struct.Struct('<BHB')          # version, seq, n
ZONE_COUNTS = (16, 64)
MAX_BUFFER = 4096                        # bytes kept while searching


def crc16(data: bytes) -> int:
    """Return CRC-16/CCITT-FALSE of data."""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) if crc & 0x8000 else (crc << 1)
            crc &= 0xFFFF
    return crc


def frame_length(n: int) -> int:
    """Return the total length in bytes of a frame with n zones."""
    return len(MAGIC) + HEADER.size + 3 * n + 2


@dataclass(frozen=True)
class Frame:
    """One decoded frame."""

    seq: int
    distances_mm: List[int]
    status: List[int]

    def ranges_m(self, valid_status: Sequence[int], min_m: float,
                 max_m: float) -> List[float]:
        """Return metres per zone, NaN where the zone is not valid."""
        out = []
        for mm, st in zip(self.distances_mm, self.status):
            r = mm / 1000.0
            ok = st in valid_status and mm > 0 and min_m <= r <= max_m
            out.append(r if ok else math.nan)
        return out


def encode(seq: int, distances_mm: Sequence[int],
           status: Sequence[int]) -> bytes:
    """Build one frame (tests and the fake serial port)."""
    n = len(distances_mm)
    if n not in ZONE_COUNTS or len(status) != n:
        raise ValueError('need 16 or 64 zones, one status per zone')
    body = HEADER.pack(VERSION, seq & 0xFFFF, n)
    body += struct.pack(f'<{n}H', *[max(0, min(0xFFFF, d))
                                    for d in distances_mm])
    body += bytes(status)
    return MAGIC + body + struct.pack('<H', crc16(body))


class FrameParser:
    """Streaming parser; counts dropped frames."""

    def __init__(self) -> None:
        """Start with an empty buffer."""
        self._buf = bytearray()
        self.crc_errors = 0
        self.bad_headers = 0

    def feed(self, data: bytes) -> List[Frame]:
        """Add bytes; return every complete, valid frame found."""
        self._buf += data
        frames = []
        while True:
            start = self._buf.find(MAGIC)
            if start < 0:
                # Keep a trailing 'T' that may begin the next magic.
                keep = 1 if self._buf.endswith(MAGIC[:1]) else 0
                del self._buf[:len(self._buf) - keep]
                break
            if start:
                del self._buf[:start]
            if len(self._buf) < len(MAGIC) + HEADER.size:
                break
            version, seq, n = HEADER.unpack_from(self._buf, len(MAGIC))
            if version != VERSION or n not in ZONE_COUNTS:
                self.bad_headers += 1
                del self._buf[:1]          # not a frame start; search on
                continue
            total = frame_length(n)
            if len(self._buf) < total:
                break
            body = bytes(self._buf[len(MAGIC):total - 2])
            (crc,) = struct.unpack_from('<H', self._buf, total - 2)
            if crc != crc16(body):
                self.crc_errors += 1
                del self._buf[:1]
                continue
            off = HEADER.size
            dist = list(struct.unpack_from(f'<{n}H', body, off))
            status = list(body[off + 2 * n:off + 3 * n])
            frames.append(Frame(seq, dist, status))
            del self._buf[:total]
        if len(self._buf) > MAX_BUFFER:
            del self._buf[:-MAX_BUFFER]
        return frames
