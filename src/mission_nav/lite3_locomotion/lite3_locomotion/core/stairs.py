"""
Stairs checks for the crossing behaviour. ROS-free.

SPEC_MISSION_NAV.md 2.7 steps 2-6; PLAN_P4_MISSION_NAV.md task 5.

Inputs are ToF zone points in the levelled frame (tof_geometry.points_level):
x forward, y left, z above the floor under the feet, NaN for invalid zones.
"""

import math
from dataclasses import dataclass
from typing import Optional, Sequence

import numpy as np


@dataclass(frozen=True)
class StairsParams:
    """Thresholds; starting values to tune on the stairs."""

    lineup_tol_m: float = 0.03        # left/right mean range difference
    min_rise_m: float = 0.08          # a step is at least this high
    max_rise_m: float = 0.25          # and at most this high
    floor_tol_m: float = 0.04         # |z| under this counts as floor
    min_valid_zones: int = 16         # fewer valid zones: no decision
    level_fraction: float = 0.9       # share of valid zones on the floor
    exit_level_frames: int = 5
    exit_max_pitch_rad: float = 0.05
    abort_max_pitch_rad: float = 0.6
    max_heading_error_rad: float = 0.2
    crossing_timeout_s: float = 30.0


def lineup_error(ranges: Sequence[float], side: int,
                 left_cols: Sequence[int],
                 right_cols: Sequence[int]) -> Optional[float]:
    """
    Return mean range of the left columns minus the right ones (m).

    Positive: the left side is farther, so the robot faces to the left of
    square. None if either side has no valid zone.
    """
    g = np.asarray(ranges, dtype=float).reshape(side, side)
    left, right = g[:, list(left_cols)], g[:, list(right_cols)]
    if np.all(np.isnan(left)) or np.all(np.isnan(right)):
        return None
    return float(np.nanmean(left) - np.nanmean(right))


def _valid(points: np.ndarray) -> np.ndarray:
    return points[~np.isnan(points).any(axis=1)]


def stepped_profile(points: np.ndarray, p: StairsParams) -> Optional[bool]:
    """
    Return True if something rises ahead of floor seen nearer.

    With the planned mount (about 40 deg down, 60 deg field of view) the
    riser edge hides the tread, so a step and a wall at the same distance
    look the same to the ToF. The caller confirms with the lidar slice
    (0.20-0.40 m): a wall shows there, a 0.15 m step does not.
    None if too few zones are valid to decide.
    """
    v = _valid(points)
    if len(v) < p.min_valid_zones:
        return None
    floor = v[np.abs(v[:, 2]) < p.floor_tol_m]
    raised = v[v[:, 2] >= p.min_rise_m - p.floor_tol_m]
    if len(floor) == 0 or len(raised) < 3:
        return False
    return bool(np.median(raised[:, 0]) > np.median(floor[:, 0]))


def level_floor(points: np.ndarray, p: StairsParams) -> Optional[bool]:
    """Return True if nearly all valid zones lie on the floor."""
    v = _valid(points)
    if len(v) < p.min_valid_zones:
        return None
    return bool(np.mean(np.abs(v[:, 2]) < p.floor_tol_m) >= p.level_fraction)


class ExitDetector:
    """Level floor and small pitch for exit_level_frames frames in a row."""

    def __init__(self, p: StairsParams) -> None:
        """Start with no level frames counted."""
        self._p = p
        self._count = 0

    def update(self, points: np.ndarray, pitch: float) -> bool:
        """Add one ToF frame; return True once the exit condition holds."""
        level = level_floor(points, self._p)
        if level and abs(pitch) < self._p.exit_max_pitch_rad:
            self._count += 1
        else:
            self._count = 0
        return self._count >= self._p.exit_level_frames


def abort_reason(heading_error: float, pitch: float, elapsed_s: float,
                 p: StairsParams) -> str:
    """Return why the crossing must stop now, or '' to continue."""
    err = math.atan2(math.sin(heading_error), math.cos(heading_error))
    if abs(err) > p.max_heading_error_rad:
        return f'heading error {math.degrees(err):.0f} deg'
    if abs(pitch) > p.abort_max_pitch_rad:
        return f'pitch {math.degrees(pitch):.0f} deg'
    if elapsed_s > p.crossing_timeout_s:
        return f'timeout after {elapsed_s:.0f} s'
    return ''
