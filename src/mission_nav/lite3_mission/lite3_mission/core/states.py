"""Contract mission states (docs/SPEC.md section 7.2, MissionState.msg)."""

from enum import IntEnum


class ContractState(IntEnum):
    """Values of lite3_interfaces/MissionState.state."""

    UNKNOWN = 0
    EXPLORING = 1
    APPROACHING = 2
    ON_STAIRS = 3
    ON_TERRAIN = 4
    PUSHING_CURTAIN = 5
    FINISHING = 6
    PAUSED = 7
    MANUAL = 8
