"""Contract QoS profiles match docs/SPEC.md section 7.1."""

from lite3_mission_nav_common import contract_qos
import pytest
from rclpy.qos import DurabilityPolicy, HistoryPolicy, ReliabilityPolicy

RELIABLE = ReliabilityPolicy.RELIABLE
TRANSIENT_LOCAL = DurabilityPolicy.TRANSIENT_LOCAL
VOLATILE = DurabilityPolicy.VOLATILE

# Profile name: (reliability, durability, keep-last depth), from SPEC 7.1.
SPEC_7_1 = {
    'REPORTS': (RELIABLE, TRANSIENT_LOCAL, 100),
    'HINTS': (RELIABLE, VOLATILE, 10),
    'ATTENTION': (RELIABLE, TRANSIENT_LOCAL, 20),
    'MISSION_STATE': (RELIABLE, TRANSIENT_LOCAL, 1),
}


@pytest.mark.parametrize('name', list(SPEC_7_1))
def test_profile_matches_spec(name):
    """Reliability, durability, history and depth equal the SPEC row."""
    profile = getattr(contract_qos, name)
    reliability, durability, depth = SPEC_7_1[name]
    assert profile.reliability == reliability
    assert profile.durability == durability
    assert profile.history == HistoryPolicy.KEEP_LAST
    assert profile.depth == depth
