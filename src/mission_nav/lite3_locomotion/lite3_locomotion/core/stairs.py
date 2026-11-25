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
    abort_pitch_hold_s: float = 0.0   # pitch over the limit this long aborts
    max_heading_error_rad: float = 0.2
    crossing_timeout_s: float = 30.0
    exit_near_m: float = 0.65         # exit: only zones this near are judged
    climb_min_pitch_rad: float = 0.15  # exit: only after tilting this much
    # Lidar confirmation of a rise (lidar_verdict).
    scan_min_range_m: float = 0.45    # the slice drops returns nearer
    scan_margin_m: float = 0.05       # rise this far past it to judge
    min_tread_m: float = 0.12         # scan return this far behind the rise
    scan_wall_min_hits: int = 5       # returns at the rise to call a wall
    # ToF confirmation of a near rise (tof_verdict).
    tof_confirm_max_m: float = 0.55   # rise no farther than this to judge
    face_tol_m: float = 0.05          # points this near the rise are its face
    step_max_height_m: float = 0.19   # a face seen higher than this is a wall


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


def rise_distance(points: np.ndarray, p: StairsParams) -> Optional[float]:
    """Return how far ahead (m) the rise seen by the ToF starts, or None."""
    v = _valid(points)
    raised = v[v[:, 2] >= p.min_rise_m - p.floor_tol_m]
    if len(raised) < 3:
        return None
    return float(np.percentile(raised[:, 0], 20.0))


def corridor_ahead(xy: np.ndarray, half_width_m: float) -> np.ndarray:
    """Return the forward distances of scan points straight ahead."""
    if len(xy) == 0:
        return np.empty(0)
    m = (xy[:, 0] > 0.0) & (np.abs(xy[:, 1]) <= half_width_m)
    return xy[m, 0]


@dataclass(frozen=True)
class RailWindow:
    """Where the two sides of the stairs are looked for in the scan."""

    forward_min_m: float            # ahead of the robot, from the line-up
    forward_max_m: float            # point: past the cell side, short of
    #                                 the first riser the slice shows
    side_min_m: float               # to each side of straight ahead
    side_max_m: float
    min_hits: int                   # returns needed on each side
    side_percentile: float          # of the distances to the side: a side
    #                                 is its outer returns, not a riser's
    width_min_m: float              # between the two sides: anything else
    width_max_m: float              # is not a pair of rails


def rail_offset(xy: np.ndarray, w: RailWindow) -> Optional[float]:
    """
    Return how far left of the middle between the stairs' sides the robot is.

    The competition stairs have a rail over a wall panel along each side
    (owner's photos, 2026-11-25), closer together than the cell is wide and
    in the lidar slice from the floor. xy: scan points in the robot's level
    frame (x forward, y left). Each side is the side_percentile of the
    sideways distances of its returns in the window: a riser that shows in
    the slice lies between the sides and must not pull them in. None if a
    side has fewer than min_hits returns or the two are not width_min_m to
    width_max_m apart: no rails, or something else.
    """
    if len(xy) == 0:
        return None
    m = (xy[:, 0] >= w.forward_min_m) & (xy[:, 0] <= w.forward_max_m) & \
        (np.abs(xy[:, 1]) >= w.side_min_m) & (np.abs(xy[:, 1]) <= w.side_max_m)
    left, right = xy[m & (xy[:, 1] > 0.0), 1], xy[m & (xy[:, 1] < 0.0), 1]
    if len(left) < w.min_hits or len(right) < w.min_hits:
        return None
    y_left = float(np.percentile(left, w.side_percentile))
    y_right = -float(np.percentile(-right, w.side_percentile))
    if not w.width_min_m <= y_left - y_right <= w.width_max_m:
        return None
    # The middle is at (y_left + y_right) / 2 in the robot's frame; the
    # robot is that far to its other side.
    return -(y_left + y_right) / 2.0


WALL, STEP, UNSURE = 'wall', 'step', 'unsure'


def lidar_verdict(rise_x: Optional[float], ahead: np.ndarray,
                  p: StairsParams) -> str:
    """
    Tell a step from a wall with the lidar slice.

    The slice (0.20-0.40 m above the feet) passes over a first step of up
    to 0.15 m, so a step shows nothing where the ToF sees the rise: the
    nearest returns are the next riser, a tread farther on, or none. A wall
    shows returns at the rise. ahead: forward distances of the scan points
    in the corridor ahead (corridor_ahead). UNSURE if the ToF gives no rise
    distance or the rise is too near for the slice to show a wall there.
    """
    if rise_x is None or rise_x < p.scan_min_range_m + p.scan_margin_m:
        return UNSURE
    at_rise = int(np.sum(ahead < rise_x + p.min_tread_m))
    return WALL if at_rise >= p.scan_wall_min_hits else STEP


def tof_verdict(points: np.ndarray, rise_x: Optional[float],
                p: StairsParams) -> str:
    """
    Tell a step from a wall with the ToF, for a rise near the robot.

    In a 1 m cell the robot stands about 0.5 m from the first riser, nearer
    than the lidar slice shows a wall (lidar_verdict). That near, the ToF's
    upper rows look over a first step of 0.15 m onto the tread and the next
    riser, a tread farther on, while a wall fills them at the rise itself.
    So the face of the rise, seen higher than step_max_height_m by at least
    two zones, is a wall.
    UNSURE beyond tof_confirm_max_m (the upper rows no longer reach that
    height at the face) or with too few points on the face.
    """
    if rise_x is None or rise_x > p.tof_confirm_max_m:
        return UNSURE
    v = _valid(points)
    face = v[(np.abs(v[:, 0] - rise_x) <= p.face_tol_m)
             & (v[:, 2] >= p.min_rise_m - p.floor_tol_m)]
    if len(face) < 3:
        return UNSURE
    # Two zones, so one noisy zone does not make a wall; the top row of
    # zones is the only one that reaches that height at the far end.
    return WALL if int(np.sum(face[:, 2] > p.step_max_height_m)) >= 2 \
        else STEP


def level_floor(points: np.ndarray, p: StairsParams,
                max_x: float = math.inf) -> Optional[bool]:
    """
    Return True if nearly all valid zones lie on the floor.

    Only zones no farther ahead than max_x are judged. None if fewer than
    min_valid_zones of them are valid.
    """
    v = _valid(points)
    v = v[v[:, 0] <= max_x]
    if len(v) < p.min_valid_zones:
        return None
    return bool(np.mean(np.abs(v[:, 2]) < p.floor_tol_m) >= p.level_fraction)


class ExitDetector:
    """
    The end of the stairs: level floor near the robot and a level body.

    Both for exit_level_frames frames in a row, and only after the body has
    tilted by climb_min_pitch_rad, so the level floor before the first step
    does not count. Only zones within exit_near_m are judged: the cell
    after the stairs is 1 m long, so its far wall is in the ToF's view
    while the robot steps off the last step.
    """

    def __init__(self, p: StairsParams) -> None:
        """Start with no level frames counted."""
        self._p = p
        self._count = 0
        self._tilted = False

    def update(self, points: np.ndarray, pitch: float) -> bool:
        """Add one ToF frame; return True once the exit condition holds."""
        if abs(pitch) >= self._p.climb_min_pitch_rad:
            self._tilted = True
        level = level_floor(points, self._p, self._p.exit_near_m)
        if self._tilted and level and \
                abs(pitch) < self._p.exit_max_pitch_rad:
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


def lidar_wall_ahead(ahead: np.ndarray, max_m: float, min_hits: int) -> bool:
    """
    Return True if the lidar slice shows a wall within max_m straight ahead.

    For crossing without the ToF: the robot stands on the line-up point, so
    the first riser is at a known distance and max_m is that distance plus a
    tread. The slice (slice.yaml, above the first step) passes over it;
    a wall at the riser shows min_hits or more returns nearer than max_m.
    ahead: forward distances of the corridor returns (corridor_ahead).
    """
    return int(np.sum(ahead < max_m)) >= min_hits


class PitchExitDetector:
    """
    The end of the stairs from body pitch alone (crossing without the ToF).

    The stairs are three steps up, a platform and three steps down (spec
    2.7), so a level body on the platform is not the end. Pitch is taken
    relative to the pitch at the start of the climb (the IMU reads an offset
    while standing). The exit is: tilted by climb_min_pitch_rad one way (up),
    then by climb_min_pitch_rad the other way (down), then within
    exit_max_pitch_rad of the start pitch for exit_level_frames ticks.
    """

    def __init__(self, p: StairsParams, pitch0: float) -> None:
        """Start with the pitch at the start of the climb."""
        self._p = p
        self._ref = pitch0
        self._up_sign = 0.0
        self._down = False
        self._count = 0

    @property
    def phase(self) -> str:
        """Return 'level', 'up' or 'down': how far through the stairs."""
        if self._down:
            return 'down'
        return 'up' if self._up_sign else 'level'

    def update(self, pitch: float) -> bool:
        """Add one pitch sample; return True once the exit condition holds."""
        d = pitch - self._ref
        lim = self._p.climb_min_pitch_rad
        if not self._up_sign and abs(d) >= lim:
            self._up_sign = math.copysign(1.0, d)
        elif self._up_sign and d * self._up_sign <= -lim:
            self._down = True
        if self._down and abs(d) < self._p.exit_max_pitch_rad:
            self._count += 1
        else:
            self._count = 0
        return self._count >= self._p.exit_level_frames
