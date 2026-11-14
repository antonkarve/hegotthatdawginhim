"""ContractState mirrors lite3_interfaces/MissionState exactly."""

from lite3_interfaces.msg import MissionState
from lite3_mission.core.states import ContractState


def test_values_match_message_constants():
    """Every enum member equals the STATE_<name> constant."""
    for state in ContractState:
        assert getattr(MissionState, 'STATE_' + state.name) == state.value


def test_no_missing_states():
    """The message defines no state the enum lacks."""
    msg_states = {n for n in dir(MissionState) if n.startswith('STATE_')}
    assert msg_states == {'STATE_' + s.name for s in ContractState}
