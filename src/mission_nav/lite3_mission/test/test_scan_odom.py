"""Tests for core/scan_odom.py (scan-matching position correction)."""

import math

from lite3_mission.core import scan_odom
from lite3_mission.core.scan_odom import (
    icp, scan_points, ScanOdometry, ScanOdomParams)
import numpy as np
import pytest

P = ScanOdomParams()
ROOM = (-1.5, 2.5, -1.2, 2.2)            # walls x0, x1, y0, y1 (world)
BOX = (0.8, 1.2, 0.9, 1.3)               # a prop inside


def cast(x, y, yaw, n=720, rmax=8.0):
    """Ranges from a pose to the room walls and the box (2D), 720 beams."""
    out = []
    for k in range(n):
        a = -math.pi + 2 * math.pi * k / n + yaw
        dx, dy = math.cos(a), math.sin(a)
        best = rmax
        for x0, x1, y0, y1, inside in [(*ROOM, True), (*BOX, False)]:
            for t in _box_hits(x, y, dx, dy, x0, x1, y0, y1):
                if 1e-6 < t < best:
                    best = t
        out.append(best if best < rmax else math.inf)
    return out, -math.pi, 2 * math.pi / n


def _box_hits(x, y, dx, dy, x0, x1, y0, y1):
    hits = []
    for xv in (x0, x1):
        if abs(dx) > 1e-12:
            t = (xv - x) / dx
            if y0 <= y + t * dy <= y1:
                hits.append(t)
    for yv in (y0, y1):
        if abs(dy) > 1e-12:
            t = (yv - y) / dy
            if x0 <= x + t * dx <= x1:
                hits.append(t)
    return hits


def pts(x, y, yaw):
    r, amin, inc = cast(x, y, yaw)
    return scan_points(r, amin, inc, 0.1, 10.0)


@pytest.mark.parametrize('use_scipy', [True, False])
def test_icp_recovers_motion(monkeypatch, use_scipy):
    if not use_scipy:
        monkeypatch.setattr(scan_odom, 'cKDTree', None)
    a, b = pts(0.0, 0.0, 0.0), pts(0.12, -0.05, 0.1)
    th, tx, ty, res = icp(b, a, 0.1, P)       # b's frame into a's frame
    assert th == pytest.approx(0.1, abs=0.01)
    assert (tx, ty) == pytest.approx((0.12, -0.05), abs=0.01)
    assert res < 0.02


def test_corrects_false_leg_translation():
    """Leg odometry claims 1 m; the robot turned on the spot."""
    so = ScanOdometry(P)
    so.update(pts(0.3, 0.2, 0.0), 0.3, 0.2, 0.0)
    leg_x = 0.3
    for k in range(1, 11):                   # 10 scans, 90 deg turn
        yaw = math.radians(9 * k)
        leg_x += 0.1                         # false leg drift
        assert so.update(pts(0.3, 0.2, yaw), leg_x, 0.2, yaw)
    x, y = leg_x + so.offset[0], 0.2 + so.offset[1]
    assert (x, y) == pytest.approx((0.3, 0.2), abs=0.03)
    assert so.rejected == 0


def test_tracks_true_motion():
    so = ScanOdometry(P)
    so.update(pts(0.0, 0.0, 0.0), 5.0, 5.0, 0.0)    # leg frame offset
    for k in range(1, 9):
        x = 0.05 * k
        so.update(pts(x, 0.0, 0.0), 5.0 + 2 * x, 5.0, 0.0)  # leg overshoots
    assert 5.0 + 2 * 0.4 + so.offset[0] == pytest.approx(5.0 + 0.4, abs=0.03)


def test_slow_motion_with_quantised_ranges():
    """1 cm per scan, ranges rounded to 2.5 cm (as the fake robot's scan)."""
    def qpts(x, y, yaw):
        r, amin, inc = cast(x, y, yaw)
        r = [round(v / 0.025) * 0.025 if math.isfinite(v) else v for v in r]
        return scan_points(r, amin, inc, 0.1, 10.0)
    so = ScanOdometry(P)
    so.update(qpts(0.0, 0.0, 0.0), 0.0, 0.0, 0.0)
    for k in range(1, 51):                   # 0.5 m at 1 cm per scan
        so.update(qpts(0.01 * k, 0.0, 0.0), 0.0, 0.0, 0.0)  # leg says still
    assert so.offset[0] == pytest.approx(0.5, abs=0.05)
    assert so.keyframes >= 4


def test_falls_back_to_leg_without_points():
    so = ScanOdometry(P)
    so.update(pts(0.0, 0.0, 0.0), 0.0, 0.0, 0.0)
    assert so.update(np.zeros((5, 2)), 0.2, 0.0, 0.0) is False
    assert so.offset == pytest.approx((0.0, 0.0))
    assert so.rejected == 1
