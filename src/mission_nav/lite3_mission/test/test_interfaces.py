"""P0 G4 (and P3): internal interface fields match SPEC_MISSION_NAV.md 4."""

from lite3_mission_nav_interfaces.action import (
    ClearLidar, CrossStairs, CrossTerrain, PushCurtain)
from lite3_mission_nav_interfaces.srv import NextGoal, SetGait
import pytest

EXPECTED = {
    CrossStairs.Goal: {
        'lineup_pose': 'geometry_msgs/PoseStamped',
        'crossing_heading': 'float',
    },
    CrossStairs.Result: {'success': 'boolean', 'error': 'string',
                         'engaged': 'boolean'},
    CrossStairs.Feedback: {'stage': 'string'},
    CrossTerrain.Goal: {
        'route': 'sequence<geometry_msgs/PoseStamped>',
    },
    CrossTerrain.Result: {'success': 'boolean', 'error': 'string',
                          'engaged': 'boolean'},
    CrossTerrain.Feedback: {'stage': 'string', 'progress_m': 'float'},
    ClearLidar.Goal: {'arc_rad': 'float', 'timeout_s': 'float'},
    ClearLidar.Result: {'success': 'boolean', 'error': 'string'},
    ClearLidar.Feedback: {'front_share': 'float'},
    PushCurtain.Goal: {
        'start_pose': 'geometry_msgs/PoseStamped',
        'push_distance_m': 'float',
    },
    PushCurtain.Result: {'success': 'boolean', 'error': 'string'},
    PushCurtain.Feedback: {'distance_pushed_m': 'float'},
    SetGait.Request: {'gait': 'uint8'},
    SetGait.Response: {'success': 'boolean', 'error': 'string'},
    NextGoal.Request: {
        'last_outcome': 'uint8',
        'last_goal': 'geometry_msgs/PoseStamped',
    },
    NextGoal.Response: {
        'kind': 'uint8',
        'goal': 'geometry_msgs/PoseStamped',
        'cell_x': 'int32',
        'cell_y': 'int32',
        'heading': 'float',
        'route': 'sequence<geometry_msgs/PoseStamped>',
        'unreached_cells': 'sequence<int32>',
    },
}


@pytest.mark.parametrize('msg_type', list(EXPECTED),
                         ids=lambda t: t.__qualname__)
def test_fields_match_spec(msg_type):
    """Field names, order and types match the spec exactly."""
    fields = msg_type.get_fields_and_field_types()
    assert list(fields.items()) == list(EXPECTED[msg_type].items())


def test_gait_constants():
    """Gait constants in SetGait match the spec."""
    assert SetGait.Request.GAIT_NORMAL == 0
    assert SetGait.Request.GAIT_STAIRS == 1
    assert SetGait.Request.GAIT_TERRAIN == 2


def test_next_goal_constants():
    """Outcome and kind constants in NextGoal match the plan."""
    assert NextGoal.Request.OUTCOME_NONE == 0
    assert NextGoal.Request.OUTCOME_REACHED == 1
    assert NextGoal.Request.OUTCOME_FAILED == 2
    assert NextGoal.Response.KIND_NONE == 0
    assert NextGoal.Response.KIND_CELL == 1
    assert NextGoal.Response.KIND_FRONTIER == 2
    assert NextGoal.Response.KIND_WAIT == 3
    assert NextGoal.Response.KIND_FINAL == 4
    assert NextGoal.Response.KIND_STAIRS == 5
    assert NextGoal.Response.KIND_TERRAIN == 6
    assert NextGoal.Response.KIND_CURTAIN == 7
