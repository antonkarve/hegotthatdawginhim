"""
QoS profiles for the contract topics (docs/SPEC.md section 7.1).

Fixed by the interface contract, not tunable parameters.
"""

from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy


def _profile(depth: int, durability: DurabilityPolicy) -> QoSProfile:
    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=depth,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=durability,
    )


MISSION_STATE = _profile(1, DurabilityPolicy.TRANSIENT_LOCAL)
LAUNCH_CMD_VEL = _profile(1, DurabilityPolicy.VOLATILE)
LAUNCH_STATUS = _profile(1, DurabilityPolicy.TRANSIENT_LOCAL)
