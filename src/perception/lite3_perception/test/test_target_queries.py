"""Plan P9b T1-T2: core/target_queries.py (view choice, per-cell book)."""

import math

from lite3_perception.core.target_queries import (
    choose_view, TargetBook, View, view_offset)

P = 1.02


def _v(camera, x, y, yaw_deg, stamp=0.0, hfov=96.0):
    return View(camera, stamp, x, y, math.radians(yaw_deg), hfov)


def test_offset_limits():
    cell = (2, 0)                                  # centre (2.04, 0)
    assert view_offset(_v('front', 0.0, 0.0, 0.0, hfov=69.6), cell, P,
                       0.8, 0.7, 3.0) == 0.0
    # inside the cell
    assert view_offset(_v('front', 2.0, 0.0, 0.0), cell, P, 0.8, 0.7,
                       3.0) is None
    # too far, too near
    assert view_offset(_v('front', -1.5, 0.0, 0.0), cell, P, 0.8, 0.7,
                       3.0) is None
    assert view_offset(_v('front', 1.6, 0.0, 0.0), cell, P, 0.8, 0.7,
                       3.0) is None
    # 40 deg off a 69.6 deg camera: beyond 0.8 of the half FOV
    assert view_offset(_v('front', 0.0, 0.0, -40.0, hfov=69.6), cell, P,
                       0.8, 0.7, 3.0) is None
    # looking away
    assert view_offset(_v('left', 0.0, 0.0, 180.0), cell, P, 0.8, 0.7,
                       3.0) is None


def test_best_view_and_other_camera_on_a_near_tie():
    cell = (0, 1)                                  # beside a robot at (0, 0)
    left = _v('left', 0.0, -0.1, 90.0, 1.0)        # dead on
    front = _v('front', 0.0, -0.1, 0.0, 1.0, hfov=69.6)   # 90 deg off
    assert choose_view([left, front], cell, P, 'front') == left
    # a right-camera frame nearly as good as the left one wins for 'left'
    a = _v('left', 0.0, -0.1, 90.0, 2.0)
    b = _v('right', 0.05, 2.1, -95.0, 2.0)          # opposite side, 5 deg off
    assert view_offset(b, cell, P, 0.8, 0.7, 3.0) < 0.1
    assert choose_view([a, b], cell, P, 'left') == b      # other camera
    assert choose_view([a, b], cell, P, 'right') == a     # the best
    assert choose_view([front], cell, P, 'left') is None


def test_newest_frame_on_equal_offsets():
    cell = (2, 0)
    old = _v('front', 0.0, 0.0, 0.0, 1.0)
    new = _v('front', 0.0, 0.0, 0.0, 2.0)
    assert choose_view([old, new], cell, P, 'left') == new


def test_book_limits_per_cell():
    b = TargetBook(max_per_cell=2, min_gap_s=4.0)
    c = (3, 2)
    assert b.due(c, 10.0, scene_known=False)
    assert not b.due(c, 10.0, scene_known=True)
    b.sent(c, 10.0)
    assert not b.due(c, 12.0, False)               # gap
    assert b.due(c, 14.0, False)
    b.sent(c, 14.0)
    assert not b.due(c, 30.0, False) and b.count(c) == 2
    assert b.due((0, 1), 30.0, False)              # other cells unaffected
