"""Tests for core.frames (P1 gate G6)."""

import math

from lite3_mission.core.frames import (
    quat_from_rpy, rpy_from_quat, split_pose)
import pytest


def _mul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz)


def _same_rotation(a, b):
    dot = sum(p * q for p, q in zip(a, b))
    return abs(abs(dot) - 1.0) < 1e-9


@pytest.mark.parametrize('rpy', [
    (0.0, 0.0, 0.0), (0.3, -0.2, 1.0), (-0.7, 0.5, -2.5), (0.1, 0.4, 3.1)])
def test_rpy_round_trip(rpy):
    """Euler -> quaternion -> Euler returns the input."""
    assert rpy_from_quat(quat_from_rpy(*rpy)) == pytest.approx(rpy, abs=1e-9)


def test_identity():
    """Zero angles give the identity quaternion."""
    assert quat_from_rpy(0.0, 0.0, 0.0) == pytest.approx((0, 0, 0, 1))


def test_split_composes_to_full_orientation():
    """Footprint yaw times base tilt equals the full ZYX orientation."""
    roll, pitch, yaw = 0.2, -0.35, 1.2
    footprint, base = split_pose(1.0, 2.0, 0.32, yaw, roll, pitch)
    composed = _mul(footprint.quaternion(), base.quaternion())
    assert _same_rotation(composed, quat_from_rpy(roll, pitch, yaw))


def test_split_keeps_position_and_height():
    """Planar position goes to the footprint, height to the base offset."""
    footprint, base = split_pose(1.0, -2.0, 0.32, 0.5, 0.0, 0.0)
    assert (footprint.x, footprint.y) == (1.0, -2.0)
    assert base.z == 0.32


def test_split_wraps_yaw():
    """Yaw is wrapped into (-pi, pi]."""
    footprint, _ = split_pose(0.0, 0.0, 0.0, 3 * math.pi / 2, 0.0, 0.0)
    assert footprint.yaw == pytest.approx(-math.pi / 2)


def test_footprint_has_no_tilt():
    """The footprint quaternion carries yaw only."""
    footprint, _ = split_pose(0.0, 0.0, 0.3, 0.8, 0.4, -0.3)
    roll, pitch, yaw = rpy_from_quat(footprint.quaternion())
    assert (roll, pitch) == pytest.approx((0.0, 0.0), abs=1e-12)
    assert yaw == pytest.approx(0.8)
