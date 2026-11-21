"""Tests for core/serial_protocol.py (P4 gate G1: serial frame parsing)."""

import math
import random

from lite3_tof.core.serial_protocol import (
    crc16, encode, frame_length, FrameParser)
import pytest

VALID = (5, 9)


def frame(seq=1, n=64, mm=500, st=5):
    return encode(seq, [mm + i for i in range(n)], [st] * n)


def test_crc_reference_value():
    """CRC-16/CCITT-FALSE of '123456789' is 0x29B1 (standard check)."""
    assert crc16(b'123456789') == 0x29B1


def test_round_trip_64_and_16_zones():
    for n in (64, 16):
        f = FrameParser().feed(frame(seq=7, n=n))
        assert len(f) == 1 and f[0].seq == 7
        assert f[0].distances_mm == [500 + i for i in range(n)]
        assert len(frame(n=n)) == frame_length(n)


def test_split_across_chunks():
    data = frame(1) + frame(2)
    p = FrameParser()
    got = []
    for i in range(0, len(data), 7):
        got += p.feed(data[i:i + 7])
    assert [f.seq for f in got] == [1, 2]


def test_garbage_and_text_ignored():
    p = FrameParser()
    data = b'esp32_tof error: init_sensor\r\nTT\x00F' + frame(3) + b'xyz'
    assert [f.seq for f in p.feed(data)] == [3]


def test_corrupt_frame_dropped_next_kept():
    bad = bytearray(frame(1))
    bad[20] ^= 0xFF
    p = FrameParser()
    assert [f.seq for f in p.feed(bytes(bad) + frame(2))] == [2]
    assert p.crc_errors >= 1


def test_lost_byte_resync():
    lossy = bytearray(frame(1))
    del lossy[30]
    p = FrameParser()
    assert [f.seq for f in p.feed(bytes(lossy) + frame(2))] == [2]


def test_random_noise_never_yields_frames():
    rng = random.Random(4)
    noise = bytes(rng.randrange(256) for _ in range(20000))
    assert FrameParser().feed(noise) == []


def test_ranges_valid_and_nan():
    dist = [0, 150, 500, 3600] + [500] * 60
    status = [5, 5, 9, 5] + [255] + [5] * 59
    f = FrameParser().feed(encode(1, dist, status))[0]
    r = f.ranges_m(VALID, 0.05, 3.5)
    assert math.isnan(r[0])                  # no target
    assert r[1] == pytest.approx(0.15)
    assert r[2] == pytest.approx(0.5)        # status 9 valid
    assert math.isnan(r[3])                  # beyond max range
    assert math.isnan(r[4])                  # invalid status


def test_encode_rejects_bad_zone_count():
    with pytest.raises(ValueError):
        encode(1, [1] * 10, [5] * 10)
