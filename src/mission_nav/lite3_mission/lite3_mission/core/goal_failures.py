"""
Why a Nav2 goal failed, from what exploration can see (overnight plan D2).

ROS-free. Nav2 Humble's NavigateToPose result carries no error code, so a
failure is classified from the Nav2 log lines (/rosout) seen while the goal
ran and from exploration's own view of the pose transform and the map:

- STALE_POSE: the robot pose was old or missing (run7, 2026-11-26:
  odom -> base_footprint 7 to 14 s late, every goal failed with
  "extrapolation into the future" and "Controller patience exceeded"
  although the cells were open). Wins over everything else: whatever else
  Nav2 said was said with a wrong pose.
- COLLISION: the controller refused to drive on ("detected collision ahead").
- STUCK: the controller made no progress ("Controller patience exceeded").
- NO_PATH: the planner found no path, with a fresh map. The only reason that
  counts towards writing a cell off.
- UNKNOWN: none of these (for example the goal timed out).

Only NO_PATH says something about the cell; the others are retried later.
"""

from dataclasses import dataclass
from typing import Iterable, Optional, Tuple

STALE_POSE = 'stale pose'
COLLISION = 'collision ahead'
STUCK = 'no progress'
NO_PATH = 'no path'
UNKNOWN = 'unknown'

# Substrings of Nav2 Humble log messages (robot launch logs, 2026-11-25),
# matched case-insensitively.
STALE_PATTERNS = (
    'extrapolation into the future',
    'transform data too old',
    'unable to transform robot pose',
    'start position is off the global costmap',
    'robot is out of bounds of the costmap',
)
COLLISION_PATTERNS = ('detected collision ahead',)
STUCK_PATTERNS = ('controller patience exceeded', 'failed to make progress')
NO_PATH_PATTERNS = (
    'failed to create plan',
    'failed to generate a valid path',
    'no valid path',
)


@dataclass(frozen=True)
class FailureEvidence:
    """What exploration saw while one goal ran."""

    log_lines: Tuple[str, ...]      # Nav2 log messages during the goal
    max_tf_age_s: float             # oldest robot pose seen (inf: none)
    map_age_s: float                # map age at the failure


def _first_match(lines: Iterable[str], patterns) -> Optional[str]:
    for line in lines:
        low = line.lower()
        if any(p in low for p in patterns):
            return line
    return None


def classify(ev: FailureEvidence, tf_stale_s: float,
             map_fresh_s: float) -> Tuple[str, str]:
    """
    Return (reason, evidence) for a failed goal.

    evidence is the log line or measurement the reason rests on, for the log.
    """
    if ev.max_tf_age_s > tf_stale_s:
        return STALE_POSE, f'robot pose up to {ev.max_tf_age_s:.1f} s old'
    line = _first_match(ev.log_lines, STALE_PATTERNS)
    if line is not None:
        return STALE_POSE, line
    line = _first_match(ev.log_lines, COLLISION_PATTERNS)
    if line is not None:
        return COLLISION, line
    line = _first_match(ev.log_lines, STUCK_PATTERNS)
    if line is not None:
        return STUCK, line
    line = _first_match(ev.log_lines, NO_PATH_PATTERNS)
    if line is not None:
        if ev.map_age_s <= map_fresh_s:
            return NO_PATH, line
        return UNKNOWN, f'{line} (map {ev.map_age_s:.0f} s old)'
    return UNKNOWN, 'no Nav2 reason seen'


def counts_against_cell(reason: Optional[str]) -> bool:
    """Return whether a failure counts towards writing the goal's cell off."""
    return reason is None or reason == NO_PATH
