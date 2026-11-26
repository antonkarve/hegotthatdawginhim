"""
QoS profiles for the contract topics (docs/SPEC.md section 7.1).

These are fixed by the interface contract, not tunable parameters.
"""

from rclpy.qos import (
    DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy)


def _profile(depth: int, durability: DurabilityPolicy) -> QoSProfile:
    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=depth,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=durability,
    )


REPORTS = _profile(20, DurabilityPolicy.TRANSIENT_LOCAL)
HINTS = _profile(10, DurabilityPolicy.VOLATILE)
ATTENTION = _profile(20, DurabilityPolicy.TRANSIENT_LOCAL)
MISSION_STATE = _profile(1, DurabilityPolicy.TRANSIENT_LOCAL)
LAUNCH_CMD = _profile(1, DurabilityPolicy.VOLATILE)   # /launch_seq/cmd_vel

# Latched internal topics (map, keepout mask): late subscribers get the last
# message. Matches the usual QoS of SLAM map publishers.
LATCHED = _profile(1, DurabilityPolicy.TRANSIENT_LOCAL)
