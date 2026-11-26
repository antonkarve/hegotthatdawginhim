"""Contract checks: lite3_interfaces fields and contract QoS (docs/SPEC.md 7)."""

from lite3_interfaces.msg import AttentionRequest, Hint, MissionState, Report
from lite3_perception import contract_qos
import pytest
from rclpy.qos import DurabilityPolicy, HistoryPolicy, ReliabilityPolicy

EXPECTED_FIELDS = {
    Report: {
        'header': 'std_msgs/Header', 'task_id': 'string',
        'task_type': 'string', 'scene_type': 'string', 'label': 'string',
        'has_cell': 'boolean', 'cell_x': 'int32', 'cell_y': 'int32',
        'position': 'geometry_msgs/Point', 'message': 'string',
        'score': 'float', 'status': 'uint8', 'detail': 'string',
    },
    Hint: {
        'header': 'std_msgs/Header', 'hint_id': 'uint32', 'kind': 'uint8',
        'near_cell_x': 'int32', 'near_cell_y': 'int32',
        'far_cell_x': 'int32', 'far_cell_y': 'int32',
        'position': 'geometry_msgs/Point', 'confidence': 'float',
    },
    AttentionRequest: {
        'header': 'std_msgs/Header', 'request_id': 'uint32', 'type': 'uint8',
        'cancel': 'boolean', 'has_target': 'boolean', 'cell_x': 'int32',
        'cell_y': 'int32', 'has_point': 'boolean',
        'point': 'geometry_msgs/Point', 'priority': 'uint8',
        'expires': 'builtin_interfaces/Time', 'reason': 'string',
    },
    MissionState: {'header': 'std_msgs/Header', 'state': 'uint8'},
}

EXPECTED_CONSTANTS = {
    (Report, 'STATUS_'): {'NONE': 0, 'PENDING': 1, 'ACCEPTED': 2,
                          'REJECTED': 3, 'FAILING': 4, 'INVALID': 5,
                          'DRY_RUN': 6},
    (Hint, 'KIND_'): {'UNKNOWN': 0, 'CURTAIN': 1, 'STAIRS': 2,
                      'UNEVEN_TERRAIN': 3, 'SLOTS': 4, 'FINAL_BOUNDARY': 5},
    (AttentionRequest, 'TYPE_'): {'UNKNOWN': 0, 'APPROACH': 1,
                                  'SECOND_VIEW': 2},
    (MissionState, 'STATE_'): {'UNKNOWN': 0, 'EXPLORING': 1,
                               'APPROACHING': 2, 'ON_STAIRS': 3,
                               'ON_TERRAIN': 4, 'PUSHING_CURTAIN': 5,
                               'FINISHING': 6, 'PAUSED': 7, 'MANUAL': 8,
                               'LAUNCH_ALIGN': 9},
}

# Section 7.1: (depth, durability); all reliable, keep last.
EXPECTED_QOS = {
    'REPORTS': (20, DurabilityPolicy.TRANSIENT_LOCAL),
    'REPORT_MARKERS': (1, DurabilityPolicy.TRANSIENT_LOCAL),
    'ALERTS': (20, DurabilityPolicy.TRANSIENT_LOCAL),
    'HINTS': (10, DurabilityPolicy.VOLATILE),
    'ATTENTION': (20, DurabilityPolicy.TRANSIENT_LOCAL),
    'MISSION_STATE': (1, DurabilityPolicy.TRANSIENT_LOCAL),
    'MISSION_START': (1, DurabilityPolicy.TRANSIENT_LOCAL),
}


@pytest.mark.parametrize('msg_type', list(EXPECTED_FIELDS),
                         ids=lambda t: t.__name__)
def test_fields_match_contract(msg_type):
    """Field names, order and types match section 7.2."""
    fields = msg_type.get_fields_and_field_types()
    assert list(fields.items()) == list(EXPECTED_FIELDS[msg_type].items())


@pytest.mark.parametrize('key', list(EXPECTED_CONSTANTS),
                         ids=lambda k: k[0].__name__)
def test_constants_match_contract(key):
    """Constant names and values match section 7.2."""
    msg_type, prefix = key
    found = {name[len(prefix):]: getattr(msg_type, name)
             for name in dir(msg_type) if name.startswith(prefix)}
    assert found == EXPECTED_CONSTANTS[key]


@pytest.mark.parametrize('name', list(EXPECTED_QOS))
def test_contract_qos(name):
    """Contract topic QoS matches section 7.1."""
    profile = getattr(contract_qos, name)
    depth, durability = EXPECTED_QOS[name]
    assert profile.depth == depth
    assert profile.durability == durability
    assert profile.reliability == ReliabilityPolicy.RELIABLE
    assert profile.history == HistoryPolicy.KEEP_LAST
