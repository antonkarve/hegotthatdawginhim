"""Tests for core/goal_failures.py: why a Nav2 goal failed (overnight D2)."""

from lite3_mission.core.goal_failures import (
    classify, COLLISION, counts_against_cell, FailureEvidence, NO_PATH,
    STALE_POSE, STUCK, UNKNOWN)
import pytest

TF_STALE_S, MAP_FRESH_S = 0.5, 5.0
# Nav2 messages as in the robot's launch logs (2026-11-25, runs 6 and 7).
RUN7 = (
    '[controller_server] Exception in transformPose: Lookup would require '
    'extrapolation into the future.  Requested time 1795620000.5 but the '
    'latest data is at time 1795619991.2, when looking up transform from '
    'frame [odom] to frame [map]',
    '[controller_server] Unable to transform robot pose into global '
    "plan's frame",
    '[controller_server] Controller patience exceeded',
)
NO_PLAN = ('[planner_server] GridBased: failed to create plan with '
           'tolerance 0.50.',
           '[planner_server] Planning algorithm GridBased failed to generate '
           'a valid path to (1.02, 2.04)')


def _why(lines=(), tf_age=0.05, map_age=1.0):
    return classify(FailureEvidence(tuple(lines), tf_age, map_age),
                    TF_STALE_S, MAP_FRESH_S)[0]


def test_run7_failures_are_a_stale_pose_not_the_cell():
    assert _why(RUN7) == STALE_POSE
    assert not counts_against_cell(STALE_POSE)


def test_an_old_pose_is_stale_whatever_nav2_said():
    assert _why(NO_PLAN, tf_age=9.0) == STALE_POSE
    assert _why((), tf_age=float('inf')) == STALE_POSE
    assert _why(NO_PLAN, tf_age=0.4) == NO_PATH


@pytest.mark.parametrize('lines, reason', [
    (('[controller_server] RegulatedPurePursuitController detected '
      'collision ahead!',), COLLISION),
    (('[controller_server] Controller patience exceeded',), STUCK),
    (NO_PLAN, NO_PATH),
    ((), UNKNOWN),
    (('[bt_navigator] Goal failed',), UNKNOWN),
])
def test_each_reason_from_its_log_line(lines, reason):
    assert _why(lines) == reason


def test_no_path_counts_only_with_a_fresh_map():
    assert _why(NO_PLAN, map_age=4.0) == NO_PATH
    assert counts_against_cell(NO_PATH)
    assert _why(NO_PLAN, map_age=12.0) == UNKNOWN
    assert not counts_against_cell(UNKNOWN)


def test_without_a_reason_a_failure_counts_as_before():
    assert counts_against_cell(None)


def test_evidence_names_the_line():
    reason, evidence = classify(FailureEvidence(RUN7[2:], 0.05, 1.0),
                                TF_STALE_S, MAP_FRESH_S)
    assert (reason, evidence) == (STUCK, RUN7[2])
