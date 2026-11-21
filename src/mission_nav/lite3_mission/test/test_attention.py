"""Tests for core/attention.py: SPEC 7.3 accept/decline rules (P3 G1)."""

import dataclasses
import math

from lite3_mission.core.attention import (
    ACCEPT, APPROACH, AttentionParams, AttentionPolicy, CANCEL_ACTIVE,
    CANCEL_QUEUED, DECLINE, QUEUE, Request, SECOND_VIEW)
from lite3_mission.core.states import ContractState as S
import pytest

PITCH = 1.02
P = AttentionParams(detour_max_s=20.0, detour_budget_fraction=0.25,
                    expected_run_s=360.0, detour_path_factor=1.5,
                    nominal_speed_mps=0.25, approach_distance_m=0.6,
                    pitch=PITCH)
ROBOT = (0.0, 0.0)


def req(rid=1, rtype=SECOND_VIEW, cell=(1, 0), expires=100.0, priority=0,
        cancel=False, has_target=True, point=None):
    return Request(rid, rtype, cancel, has_target, cell, point is not None,
                   point or (0.0, 0.0), priority, expires)


def test_budget_is_quarter_of_run():
    assert P.budget_s == pytest.approx(90.0)


def test_accept_near_request_while_exploring():
    pol = AttentionPolicy(P)
    d = pol.offer(req(cell=(1, 0)), 0.0, ROBOT, S.EXPLORING)
    # 2 x 1.02 m x 1.5 / 0.25 m/s = 12.2 s <= 20 s
    assert d.action == ACCEPT and pol.active.request_id == 1


def test_decline_too_far():
    pol = AttentionPolicy(P)
    d = pol.offer(req(cell=(2, 0)), 0.0, ROBOT, S.EXPLORING)   # 24.5 s
    assert d.action == DECLINE and 'detour' in d.reason


@pytest.mark.parametrize('state', [S.ON_STAIRS, S.ON_TERRAIN,
                                   S.PUSHING_CURTAIN, S.PAUSED, S.MANUAL,
                                   S.FINISHING, S.UNKNOWN])
def test_decline_outside_exploring(state):
    d = AttentionPolicy(P).offer(req(), 0.0, ROBOT, state)
    assert d.action == DECLINE and 'state' in d.reason


def test_decline_expired_no_target_unknown_type():
    pol = AttentionPolicy(P)
    assert pol.offer(req(expires=5.0), 5.0, ROBOT, S.EXPLORING).action \
        == DECLINE
    assert pol.offer(req(has_target=False), 0.0, ROBOT, S.EXPLORING).action \
        == DECLINE
    assert pol.offer(req(rtype=0), 0.0, ROBOT, S.EXPLORING).action == DECLINE


def test_budget_charged_with_measured_time():
    pol = AttentionPolicy(P)
    pol.offer(req(1), 0.0, ROBOT, S.EXPLORING)
    pol.end_active(85.0)                       # long detour: 85 s used
    assert pol.remaining_s() == pytest.approx(5.0)
    d = pol.offer(req(2), 90.0, ROBOT, S.EXPLORING)
    assert d.action == DECLINE and 'budget' in d.reason


def test_running_detour_capped_at_detour_max():
    """A detour accepted on a short estimate still ends at detour_max_s."""
    pol = AttentionPolicy(P)
    pol.offer(req(1, expires=1000.0), 0.0, ROBOT, S.EXPLORING)
    assert pol.active_overrun(19.9) == ''
    assert 'max' in pol.active_overrun(20.0)


def test_running_detour_capped_at_remaining_budget():
    """A detour ends when it would use the rest of the budget."""
    pol = AttentionPolicy(P)
    pol.offer(req(1), 0.0, ROBOT, S.EXPLORING)
    pol.end_active(15.0)
    assert pol.offer(req(2, expires=1000.0), 100.0, ROBOT,
                     S.EXPLORING).action == ACCEPT
    pol.used_s = 80.0                          # 10 s of budget left
    assert pol.active_overrun(109.0) == ''
    assert 'budget' in pol.active_overrun(110.0)


def test_no_overrun_without_active_detour():
    assert AttentionPolicy(P).active_overrun(1e6) == ''


def test_one_at_a_time_queue_and_priority():
    pol = AttentionPolicy(P)
    assert pol.offer(req(1), 0.0, ROBOT, S.EXPLORING).action == ACCEPT
    assert pol.offer(req(2, SECOND_VIEW, priority=9), 1.0, ROBOT,
                     S.APPROACHING).action == QUEUE
    assert pol.offer(req(3, APPROACH, priority=0), 1.0, ROBOT,
                     S.APPROACHING).action == QUEUE
    pol.end_active(5.0)
    d = pol.next_queued(5.0, ROBOT, S.EXPLORING)
    assert d.action == ACCEPT and d.request.request_id == 3   # APPROACH first
    pol.end_active(9.0)
    d = pol.next_queued(9.0, ROBOT, S.EXPLORING)
    assert d.request.request_id == 2
    pol.end_active(10.0)
    assert pol.next_queued(10.0, ROBOT, S.EXPLORING) is None


def test_queued_request_expires_before_turn():
    pol = AttentionPolicy(P)
    pol.offer(req(1), 0.0, ROBOT, S.EXPLORING)
    pol.offer(req(2, expires=3.0), 1.0, ROBOT, S.APPROACHING)
    pol.end_active(4.0)
    assert pol.next_queued(4.0, ROBOT, S.EXPLORING) is None


def test_cancel_active_and_queued():
    pol = AttentionPolicy(P)
    pol.offer(req(1), 0.0, ROBOT, S.EXPLORING)
    pol.offer(req(2), 0.0, ROBOT, S.APPROACHING)
    assert pol.offer(req(2, cancel=True), 1.0, ROBOT,
                     S.APPROACHING).action == CANCEL_QUEUED
    assert pol.offer(req(1, cancel=True), 1.0, ROBOT,
                     S.APPROACHING).action == CANCEL_ACTIVE
    assert pol.offer(req(7, cancel=True), 1.0, ROBOT,
                     S.APPROACHING).action == DECLINE


def test_active_expiry():
    pol = AttentionPolicy(P)
    pol.offer(req(1, expires=10.0), 0.0, ROBOT, S.EXPLORING)
    assert not pol.active_expired(9.9)
    assert pol.active_expired(10.0)


def test_approach_pose_faces_point_from_cell_side():
    pol = AttentionPolicy(dataclasses.replace(P, approach_distance_m=0.4))
    r = req(rtype=APPROACH, cell=(1, 0), point=(1.02, 0.5))   # wall at +y
    x, y, yaw = pol.approach_pose(r, ROBOT)
    assert (x, y) == pytest.approx((1.02, 0.1))
    assert yaw == pytest.approx(math.pi / 2)


def test_approach_pose_never_past_cell_centre():
    pol = AttentionPolicy(P)                     # 0.6 m stand-off
    r = req(rtype=APPROACH, cell=(1, 0), point=(1.02, 0.5))
    x, y, _ = pol.approach_pose(r, ROBOT)
    assert (x, y) == pytest.approx((1.02, 0.0))


def test_approach_pose_cell_centre():
    pol = AttentionPolicy(P)
    x, y, yaw = pol.approach_pose(req(cell=(0, 1)), ROBOT)
    assert (x, y) == pytest.approx((0.0, 1.02))
    assert yaw == pytest.approx(math.pi / 2)
