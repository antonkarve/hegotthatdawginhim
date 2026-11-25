"""Tests for the final-cell tape finder (core/tape.py; P8b T1)."""

import math
import os

import cv2
import numpy as np
import pytest

from lite3_perception.core.tape import (
    axis_error_deg, best_line, box_endpoints, find_lines, find_tape,
    red_mask, TapeLine, TapeParams, to_box)

FIXTURES = os.path.join(os.path.dirname(__file__), 'fixtures', 'tape')
RED = (40, 35, 200)                   # BGR, about the tape's HSV (175, 185, 200)

# Tape ends marked by eye on a gridded view of the 640 x 480 fixtures
# (Anton's photos of the practice-arena final cell, 2026-11-25).
MARKED = {
    'final_tape_clear.jpg': ((50.0, 185.0), (558.0, 206.0)),
    'final_tape_board.jpg': ((50.0, 188.0), (612.0, 192.0)),
}


def _floor(seed: int = 0, h: int = 480, w: int = 640) -> np.ndarray:
    """Grey speckled floor like the arena's."""
    rng = np.random.default_rng(seed)
    grey = rng.integers(150, 200, size=(h, w), dtype=np.uint8)
    return cv2.cvtColor(grey, cv2.COLOR_GRAY2BGR)


def _angle_deg(a, b) -> float:
    return math.degrees(math.atan2(b[1] - a[1], b[0] - a[0]))


@pytest.mark.parametrize('name', sorted(MARKED))
def test_photo_gives_one_line_along_the_tape(name):
    img = cv2.imread(os.path.join(FIXTURES, name))
    assert img is not None and img.shape[:2] == (480, 640)
    lines = find_lines(img)
    assert len(lines) == 1
    line = lines[0]
    a, b = MARKED[name]
    assert abs(math.degrees(line.angle) - _angle_deg(a, b)) <= 3.0
    assert math.dist(line.p0, a) <= 20.0
    assert math.dist(line.p1, b) <= 20.0
    assert line.thickness <= 15.0
    assert line.coverage >= 0.9


def test_synthetic_tilted_line():
    img = _floor()
    cv2.line(img, (60, 300), (580, 340), RED, 6)
    line = find_tape(img)
    assert line is not None
    assert math.dist(line.p0, (60, 300)) <= 6.0
    assert math.dist(line.p1, (580, 340)) <= 6.0
    assert abs(math.degrees(line.angle) - _angle_deg((60, 300),
                                                     (580, 340))) <= 1.0
    mx, my = line.midpoint
    assert abs(mx - 320) <= 3 and abs(my - 320) <= 3


def test_gaps_merge_into_one_line():
    img = _floor(1)
    cv2.line(img, (40, 320), (600, 330), RED, 6)
    for x0, x1 in ((150, 230), (330, 380), (450, 500)):
        img[300:350, x0:x1] = (60, 110, 160)          # wood-like occluders
    lines = find_lines(img)
    assert len(lines) == 1
    assert lines[0].length >= 540
    assert 0.5 <= lines[0].coverage < 0.9


def test_coverage_too_low_is_rejected():
    img = _floor(2)
    for x in range(40, 600, 80):
        cv2.line(img, (x, 320), (x + 15, 320), RED, 6)
    assert find_tape(img) is None


def test_survivor_sized_blob_is_rejected():
    img = _floor(3)
    cv2.rectangle(img, (250, 250), (330, 380), RED, -1)
    assert find_tape(img) is None


def test_vertical_stripe_is_rejected():
    img = _floor(4)
    cv2.line(img, (300, 100), (310, 450), RED, 8)
    assert find_tape(img) is None


def test_short_line_is_rejected():
    img = _floor(5)
    cv2.line(img, (300, 300), (360, 302), RED, 5)
    assert find_tape(img) is None


def test_thick_band_is_rejected():
    img = _floor(6)
    cv2.line(img, (40, 300), (600, 300), RED, 40)
    assert find_tape(img) is None


def test_no_red_gives_none():
    assert find_tape(_floor(7)) is None
    assert find_lines(np.zeros((480, 640, 3), np.uint8)) == []


def test_other_colours_are_ignored():
    img = _floor(8)
    cv2.line(img, (40, 300), (600, 300), (0, 200, 230), 6)    # yellow
    cv2.line(img, (40, 340), (600, 340), (20, 20, 20), 6)     # black
    cv2.line(img, (40, 380), (600, 380), (60, 110, 170), 6)   # wood brown
    assert find_tape(img) is None


def test_roi_hides_red_above_it():
    img = _floor(9)
    cv2.line(img, (40, 100), (600, 110), RED, 6)
    assert find_tape(img) is not None
    assert find_tape(img, TapeParams(roi_top=0.4)) is None
    mask = red_mask(img, TapeParams(roi_top=0.4))
    assert not mask[:192].any()


def test_best_line_prefers_longer_covered_line():
    img = _floor(10)
    cv2.line(img, (40, 300), (600, 305), RED, 6)
    cv2.line(img, (200, 420), (400, 430), RED, 6)
    lines = find_lines(img)
    assert len(lines) == 2
    best = best_line(lines)
    assert best.length >= 540
    assert best_line([]) is None


def test_endpoints_ordered_left_to_right():
    img = _floor(11)
    cv2.line(img, (600, 280), (40, 340), RED, 6)
    line = find_tape(img)
    assert line.p0[0] < line.p1[0]


def test_box_round_trip_and_scaling():
    line = TapeLine((100.0, 200.0), (500.0, 260.0), 6.0, 1.0, 1000)
    box = to_box(line)
    assert box.cx == pytest.approx(300.0) and box.cy == pytest.approx(230.0)
    assert box.length == pytest.approx(line.length)
    a, b = box_endpoints(box.cx, box.cy, box.theta, box.length)
    assert a == pytest.approx(line.p0) and b == pytest.approx(line.p1)
    half = to_box(line, 2.0, 2.0)
    assert half.length == pytest.approx(2 * line.length)
    assert half.thickness == pytest.approx(12.0)
    a, b = box_endpoints(half.cx, half.cy, half.theta, half.length)
    assert a == pytest.approx((200.0, 400.0)) and b == pytest.approx((1000.0, 520.0))


@pytest.mark.parametrize('dx,dy,err', [
    (1, 0, 0.0), (0, 1, 0.0), (-1, 0, 0.0), (0, -1, 0.0),
    (1, 1, 45.0), (math.cos(math.radians(10)), math.sin(math.radians(10)), 10.0),
    (math.cos(math.radians(-80)), math.sin(math.radians(-80)), 10.0),
])
def test_axis_error(dx, dy, err):
    assert axis_error_deg(dx, dy) == pytest.approx(err, abs=1e-6)


# Robot front camera, walk A (23 Nov), approaching the final cell: the tape
# is washed out (S 31-53) and thin. Ends marked by eye on a gridded view;
# at 267.8 s the left end fades out, so only the post end is checked.
WALK_A = os.path.join(FIXTURES, 'walkA_end_tape_265.jpg')
WALK_A_CLOSE = os.path.join(FIXTURES, 'walkA_end_tape_267.jpg')
WALK_A_NONE = os.path.join(FIXTURES, 'walkA_end_no_tape_275.jpg')


def test_walk_a_tape_between_the_posts():
    lines = find_lines(cv2.imread(WALK_A), TapeParams(roi_top=0.3))
    assert len(lines) == 1
    line = lines[0]
    a, b = (185.0, 573.0), (730.0, 520.0)
    assert abs(math.degrees(line.angle) - _angle_deg(a, b)) <= 3.0
    assert math.dist(line.p0, a) <= 20.0 and math.dist(line.p1, b) <= 20.0


def test_walk_a_tape_close_up():
    line = find_tape(cv2.imread(WALK_A_CLOSE), TapeParams(roi_top=0.3))
    assert line is not None
    a, b = (100.0, 305.0), (780.0, 346.0)
    assert abs(math.degrees(line.angle) - _angle_deg(a, b)) <= 3.0
    assert math.dist(line.p1, b) <= 20.0 and line.p0[0] <= 110.0


def test_walk_a_people_and_toys_without_tape():
    assert find_tape(cv2.imread(WALK_A_NONE), TapeParams(roi_top=0.3)) is None
