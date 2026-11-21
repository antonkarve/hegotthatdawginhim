"""Tests for core/stairs_crossing.py (P4 gate G1: line-up, exit, abort)."""

import math

from lite3_locomotion.core.stairs import StairsParams
from lite3_locomotion.core.stairs_crossing import (
    ABORTED, CLIMB, CONFIRM, CrossingMachine, CrossingParams, DONE, Inputs,
    LINEUP, REQ_NORMAL_GAIT, REQ_PAUSE_SLAM, REQ_RESUME_SLAM,
    REQ_STAIRS_GAIT, RETURN, SWITCH)
from lite3_locomotion.core.tof_geometry import (
    Box, cast, points_level, ToFMount)
import pytest

MOUNT = ToFMount(xyz=(0.30, 0.0, -0.05), pitch=math.radians(40))
BASE_H = 0.30
P = CrossingParams(stairs=StairsParams(), side=8, left_cols=(0, 1),
                   right_cols=(6, 7), climb_speed_mps=0.1, lineup_gain=2.0,
                   heading_gain=1.0, max_turn_rps=0.3, lineup_timeout_s=10.0,
                   lineup_settle_ticks=3, confirm_timeout_s=3.0,
                   request_timeout_s=5.0, data_timeout_s=1.0)
DT = 0.1


def scene(boxes=()):
    r = cast(MOUNT, 0.0, 0.0, BASE_H, boxes)
    return r, points_level(r, MOUNT, 0.0, 0.0, BASE_H)


STEP_R, STEP_P = scene([Box(0.75, 3.0, -2.0, 2.0, 0.15)])
FLAT_R, FLAT_P = scene()


def lopsided(e):
    """Ranges with the left columns e metres farther than the right."""
    r = list(STEP_R)
    for row in range(8):
        for c in (0, 1):
            r[row * 8 + c] += e
    return r


class Run:
    """Drive the machine tick by tick."""

    def __init__(self):
        self.t = 0.0
        self.m = CrossingMachine(P, 0.0)
        self.requests = []

    def tick(self, ranges=STEP_R, points=STEP_P, yaw=0.0, pitch=0.0,
             replies=None, age=0.0):
        self.t += DT
        out = self.m.step(Inputs(self.t, ranges, points, age, yaw, pitch,
                                 replies or {}))
        self.requests += out.requests
        return out


def test_happy_path():
    r = Run()
    for _ in range(3):
        out = r.tick()
    assert r.m.stage == CONFIRM
    out = r.tick()
    assert r.m.stage == SWITCH
    assert set(out.requests) == {REQ_STAIRS_GAIT, REQ_PAUSE_SLAM}
    out = r.tick()
    assert out.vx == 0.0                        # waits for both replies
    r.tick(replies={REQ_STAIRS_GAIT: (True, '')})
    assert r.m.stage == SWITCH
    r.tick(replies={REQ_PAUSE_SLAM: (True, '')})
    assert r.m.stage == CLIMB
    out = r.tick(points=STEP_P)
    assert out.vx == pytest.approx(0.1)
    for _ in range(P.stairs.exit_level_frames):
        out = r.tick(ranges=FLAT_R, points=FLAT_P)
    assert r.m.stage == RETURN and out.vx == 0.0
    assert set(out.requests) == {REQ_NORMAL_GAIT, REQ_RESUME_SLAM}
    out = r.tick(ranges=FLAT_R, points=FLAT_P,
                 replies={REQ_NORMAL_GAIT: (True, ''),
                          REQ_RESUME_SLAM: (True, '')})
    assert out.finished and out.success and r.m.stage == DONE


def test_lineup_turns_right_when_left_is_farther():
    r = Run()
    out = r.tick(ranges=lopsided(0.2))
    assert r.m.stage == LINEUP and out.wz < 0
    out = r.tick(ranges=lopsided(-0.2))
    assert out.wz > 0


def _to_climb(r):
    for _ in range(4):
        r.tick()
    r.tick(replies={REQ_STAIRS_GAIT: (True, ''), REQ_PAUSE_SLAM: (True, '')})
    assert r.m.stage == CLIMB


def test_abort_on_pitch_stops_and_finishes():
    r = Run()
    _to_climb(r)
    out = r.tick(pitch=0.8)
    assert r.m.stage == ABORTED and out.finished and not out.success
    assert 'pitch' in out.error and out.vx == 0.0 and out.wz == 0.0
    assert REQ_NORMAL_GAIT not in r.requests        # stays in AI (P4-D5)


def test_heading_held_during_climb():
    r = Run()
    _to_climb(r)
    out = r.tick(yaw=0.1)
    assert out.wz < 0 and out.vx > 0


def test_abort_when_gait_refused():
    r = Run()
    for _ in range(4):
        r.tick()
    out = r.tick(replies={REQ_STAIRS_GAIT: (False, 'cell_rule')})
    assert out.finished and 'cell_rule' in out.error


def test_abort_when_no_step_ahead():
    r = Run()
    for _ in range(3):
        r.tick(ranges=FLAT_R, points=FLAT_P)
    out = None
    for _ in range(int(P.confirm_timeout_s / DT) + 2):
        out = r.tick(ranges=FLAT_R, points=FLAT_P)
    assert out.finished and out.error == 'no step ahead'


def test_abort_when_reply_missing():
    r = Run()
    for _ in range(4):
        r.tick()
    out = None
    for _ in range(int(P.request_timeout_s / DT) + 2):
        out = r.tick()
    assert out.finished and 'no reply' in out.error


def test_abort_without_tof():
    r = Run()
    out = None
    for _ in range(int(P.data_timeout_s / DT) + 2):
        out = r.tick(ranges=None, points=None)
    assert out.finished and out.error == 'no ToF data'
