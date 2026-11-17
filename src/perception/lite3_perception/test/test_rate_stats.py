"""Tests for core/rate_stats.py and core/proc_stats.py."""

import struct

import pytest

from lite3_perception.core.proc_stats import (
    cmdline_name, cpu_percent, matches, parse_kb_field, parse_stat_ticks)
from lite3_perception.core.rate_stats import rate_stats, stamp_from_cdr


def test_even_times():
    stats = rate_stats([i * 0.1 for i in range(101)])
    assert stats.count == 101
    assert stats.mean_hz == pytest.approx(10.0)
    assert stats.median_interval_s == pytest.approx(0.1)
    assert stats.max_gap_s == pytest.approx(0.1)
    assert stats.backwards == 0


def test_gap_and_backwards():
    stats = rate_stats([0.0, 0.1, 0.2, 0.7, 0.65, 0.8])
    assert stats.max_gap_s == pytest.approx(0.5)
    assert stats.backwards == 1
    assert stats.span_s == pytest.approx(0.8)


def test_too_few():
    assert rate_stats([]) is None
    assert rate_stats([1.0]) is None


def test_stamp_from_cdr_little_and_big_endian():
    le = b'\x00\x01\x00\x00' + struct.pack('<iI', 1763370000, 123) + b'x'
    be = b'\x00\x00\x00\x00' + struct.pack('>iI', 42, 7) + b'xyz'
    assert stamp_from_cdr(le) == (1763370000, 123)
    assert stamp_from_cdr(be) == (42, 7)


def test_stamp_from_cdr_real_message():
    from rclpy.serialization import serialize_message
    from sensor_msgs.msg import Image
    msg = Image()
    msg.header.stamp.sec = 1763371234
    msg.header.stamp.nanosec = 987654321
    msg.header.frame_id = 'cam_left_optical_frame'
    msg.data = bytes(1000)
    assert stamp_from_cdr(serialize_message(msg)) == (1763371234, 987654321)


def test_stamp_from_cdr_rejects_garbage():
    with pytest.raises(ValueError):
        stamp_from_cdr(b'\x00\x01\x00')
    with pytest.raises(ValueError):
        stamp_from_cdr(b'\x07\x07' + bytes(12))


def test_parse_stat_ticks_with_spaces_in_name():
    fields = ['S'] + ['0'] * 10 + ['150', '50'] + ['0'] * 30
    stat = '1234 (python3 weird) name) ' + ' '.join(fields)
    assert parse_stat_ticks(stat) == 200


def test_parse_kb_field():
    text = 'Name:\tx\nVmRSS:\t  20480 kB\nPss:   1000 kB\n'
    assert parse_kb_field(text, 'VmRSS') == 20480
    assert parse_kb_field(text, 'Pss') == 1000
    assert parse_kb_field(text, 'VmSwap') is None


def test_cmdline_name_and_match():
    py = b'/usr/bin/python3\0/ws/install/lib/x/detector_node\0--ros-args\0'
    assert cmdline_name(py) == 'detector_node'
    assert cmdline_name(b'/opt/ros/lib/v4l2_camera/v4l2_camera_node\0') == \
        'v4l2_camera_node'
    assert cmdline_name(b'') == ''
    assert matches(py, ['detector_node'])
    assert not matches(py, ['reporter_node'])


def test_cpu_percent():
    assert cpu_percent(100, 150, 1.0, 100) == pytest.approx(50.0)
    assert cpu_percent(100, 400, 1.0, 100) == pytest.approx(300.0)
    assert cpu_percent(0, 10, 0.0, 100) == 0.0
