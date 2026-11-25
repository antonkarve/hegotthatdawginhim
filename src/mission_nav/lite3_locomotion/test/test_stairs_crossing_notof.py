"""Tests for the stairs crossing without the ToF (lidar slice and pitch only)."""

from dataclasses import replace

from lite3_locomotion.core.stairs import (
    PitchExitDetector, rail_offset, RailWindow, StairsParams)
from lite3_locomotion.core.stairs_crossing import (
    ABORTED, CENTRE, CLEAR, CLIMB, CONFIRM, CrossingMachine, CrossingParams,
    DONE, Inputs, LINEUP, REQ_NORMAL_GAIT, REQ_PAUSE_SLAM, REQ_RESUME_SLAM,
    REQ_STAIRS_GAIT, RETURN, SWITCH, TURN)
import numpy as np
import pytest

P = CrossingParams(stairs=StairsParams(), side=8, left_cols=(0, 1),
                   right_cols=(6, 7), climb_speed_mps=0.1, lineup_gain=2.0,
                   heading_gain=1.0, max_turn_rps=0.3, lineup_timeout_s=10.0,
                   lineup_settle_ticks=3, confirm_timeout_s=3.0,
                   request_timeout_s=5.0, data_timeout_s=1.0,
                   tof_enabled=False)
DT = 0.1
CLEAR_SCAN = np.full(10, 1.2)      # next riser a tread on: no wall
WALL_SCAN = np.full(10, 0.55)      # returns at the first riser: a wall
UP, DOWN = -0.3, 0.3               # pitch while climbing and descending


class Run:
    """Drive the machine tick by tick with no ToF input."""

    def __init__(self, params=P):
        self.t = 0.0
        self.m = CrossingMachine(params, 0.0)
        self.requests = []

    def tick(self, pitch=0.0, yaw=0.0, replies=None, scan=CLEAR_SCAN,
             scan_age=0.0, herr=0.0, off=0.0, along=0.0, rail=None):
        self.t += DT
        out = self.m.step(Inputs(self.t, None, None, float('inf'), yaw,
                                 pitch, replies or {}, scan, scan_age, herr,
                                 off, along, rail))
        self.requests += out.requests
        return out


def to_climb(r, pitch=0.0):
    """Line up, confirm and switch gait; return at the start of CLIMB."""
    for _ in range(P.lineup_settle_ticks + P.confirm_ticks + 1):
        r.tick(pitch=pitch)
        if r.m.stage == SWITCH:
            break
    assert r.m.stage == SWITCH
    assert set(r.requests) == {REQ_STAIRS_GAIT, REQ_PAUSE_SLAM}
    r.tick(pitch=pitch, replies={REQ_STAIRS_GAIT: (True, ''),
                                 REQ_PAUSE_SLAM: (True, '')})
    assert r.m.stage == CLIMB


def test_happy_path_up_platform_down():
    r = Run()
    to_climb(r)
    out = r.tick()
    assert out.vx == pytest.approx(P.climb_speed_mps)
    for _ in range(5):
        r.tick(pitch=UP)
    # Level on the platform is not the end of the stairs.
    for _ in range(3 * P.stairs.exit_level_frames):
        r.tick(pitch=0.0)
    assert r.m.stage == CLIMB
    for _ in range(5):
        r.tick(pitch=DOWN)
    for _ in range(P.stairs.exit_level_frames):
        r.tick(pitch=0.0)
    assert r.m.stage in (CLEAR, RETURN)
    for _ in range(20):
        r.tick()
        if REQ_NORMAL_GAIT in r.requests:
            break
    assert r.m.stage == RETURN
    out = r.tick(replies={REQ_NORMAL_GAIT: (True, ''),
                          REQ_RESUME_SLAM: (True, '')})
    assert r.m.stage == DONE and out.finished and out.success


def test_wall_aborts_before_gait():
    r = Run()
    for _ in range(10):
        out = r.tick(scan=WALL_SCAN)
        if out.finished:
            break
    assert r.m.stage == ABORTED
    assert out.error == 'wall ahead, not a step'
    assert not r.m.engaged and REQ_STAIRS_GAIT not in r.requests


def test_no_scan_aborts_after_confirm_timeout():
    r = Run()
    for _ in range(int((P.confirm_timeout_s + 2.0) / DT)):
        out = r.tick(scan=None)
        if out.finished:
            break
    assert r.m.stage == ABORTED
    assert out.error == 'no scan to confirm the step'
    assert not r.m.engaged


def test_stale_scan_does_not_confirm():
    r = Run()
    for _ in range(P.lineup_settle_ticks + P.confirm_ticks + 2):
        r.tick(scan_age=5.0)
    assert r.m.stage == CONFIRM


def test_turn_moves_onto_lineup_point():
    r = Run()
    out = r.tick(along=0.10)              # 0.10 m past the point
    assert r.m.stage == TURN
    assert out.vx < 0.0
    out = r.tick(along=-0.10)             # short of it
    assert out.vx > 0.0
    r.tick(along=0.0)
    assert r.m.stage in (LINEUP, CONFIRM)


def test_lineup_squares_on_heading():
    r = Run()
    out = r.tick(herr=0.05)               # within turn_tol, outside 0.03
    assert r.m.stage == LINEUP
    assert out.wz > 0.0                   # turns towards the direction
    for _ in range(P.lineup_settle_ticks):
        r.tick(herr=0.0)
    assert r.m.stage == CONFIRM


def test_lineup_timeout():
    r = Run(replace(P, lineup_timeout_s=1.0))
    out = r.tick(herr=0.05)
    for _ in range(30):
        out = r.tick(herr=0.05 if r.t < 0.5 else 0.08)
        if out.finished:
            break
    assert out.error == 'could not square up'


def test_pitch_offset_at_start_is_the_reference():
    r = Run()
    # The IMU reads 0.2 rad standing (the abort limit stays absolute).
    to_climb(r, pitch=0.2)
    for _ in range(10):
        r.tick(pitch=0.2)
    assert r.m.stage == CLIMB
    for p in [0.2 + UP] * 5 + [0.2 + DOWN] * 5 + \
            [0.2] * P.stairs.exit_level_frames:
        r.tick(pitch=p)
    assert r.m.stage in (CLEAR, RETURN)


def test_no_tof_data_is_not_an_abort():
    r = Run()
    to_climb(r)
    for _ in range(int(3.0 / DT)):
        out = r.tick()
    assert not out.finished and r.m.stage == CLIMB


def test_pitch_exit_detector_needs_up_then_down():
    st = StairsParams()
    d = PitchExitDetector(st, 0.0)
    assert d.phase == 'level'
    assert not any(d.update(0.0) for _ in range(10))
    d.update(UP)
    assert d.phase == 'up'
    assert not any(d.update(0.0) for _ in range(10))
    d.update(DOWN)
    assert d.phase == 'down'
    res = [d.update(0.0) for _ in range(st.exit_level_frames)]
    assert res[-1] and not any(res[:-1])


def test_pitch_exit_detector_either_sign():
    st = StairsParams()
    d = PitchExitDetector(st, 0.0)
    d.update(DOWN)                        # IMU sign convention not assumed
    d.update(UP)
    assert d.phase == 'down'
    assert [d.update(0.0) for _ in range(st.exit_level_frames)][-1]


# Descent limit: nothing looks ahead after the stairs without the ToF.

PL = replace(P, notof_descent_max_m=1.2)


def _to_descent(r):
    to_climb(r)
    for _ in range(5):
        r.tick(pitch=UP)
    for _ in range(10):
        r.tick(pitch=0.0)
    for _ in range(5):
        r.tick(pitch=DOWN)
    assert r.m.stage == CLIMB


def test_descent_limit_aborts_when_the_floor_never_reads_level():
    r = Run(PL)
    _to_descent(r)
    # Down the stairs, but the body sways past exit_max_pitch_rad for good.
    sway = 2 * P.stairs.exit_max_pitch_rad
    out = None
    for i in range(200):
        out = r.tick(pitch=sway if i % 2 else -sway)
        if out.finished:
            break
    assert r.m.stage == ABORTED
    assert out.error == 'no level floor after the descent'
    assert out.vx == 0.0 and out.wz == 0.0
    assert REQ_NORMAL_GAIT not in r.requests          # the AI state is kept
    # 1.2 m at 0.1 m/s is 120 ticks from the first tick tilted down
    # (5 of them before this loop).
    assert 110 <= i <= 120


def test_descent_limit_is_not_reached_on_a_normal_descent():
    r = Run(PL)
    _to_descent(r)
    for _ in range(80):                 # 8 s more of descent: 0.8 m
        r.tick(pitch=DOWN)
    assert r.m.stage == CLIMB
    for _ in range(P.stairs.exit_level_frames):
        r.tick(pitch=0.0)
    assert r.m.stage in (CLEAR, RETURN)


def test_descent_limit_counts_only_from_the_descent():
    r = Run(PL)
    to_climb(r)
    for _ in range(5):
        r.tick(pitch=UP)
    # A long platform: 20 s level, more than the limit, is not the descent.
    for _ in range(200):
        r.tick(pitch=0.0)
    assert r.m.stage == CLIMB


def test_no_descent_limit_by_default():
    r = Run()
    _to_descent(r)
    for _ in range(200):
        r.tick(pitch=DOWN)
    assert r.m.stage == CLIMB


def test_climb_holds_the_crossing_direction_not_the_squared_heading():
    # Squared up to 0.02 rad short of the crossing direction (inside the
    # 0.03 rad tolerance): the climb steers that last bit out.
    r = Run()
    for _ in range(P.lineup_settle_ticks + P.confirm_ticks + 1):
        r.tick(yaw=0.10, herr=0.02)
        if r.m.stage == SWITCH:
            break
    assert r.m.stage == SWITCH
    r.tick(yaw=0.10, herr=0.02, replies={REQ_STAIRS_GAIT: (True, ''),
                                         REQ_PAUSE_SLAM: (True, '')})
    assert r.m.stage == CLIMB
    out = r.tick(yaw=0.10, herr=0.02)
    assert out.vx == pytest.approx(P.climb_speed_mps)
    assert out.wz == pytest.approx(P.heading_gain * 0.02)
    # On the crossing direction (IMU yaw 0.12): no turn.
    out = r.tick(yaw=0.12, herr=0.0)
    assert out.wz == pytest.approx(0.0, abs=1e-9)


# Standing back for the wall check (the scan's blind zone).

PB = replace(P, notof_lineup_back_m=0.05)


def test_turn_stands_back_behind_the_lineup_point():
    r = Run(PB)
    out = r.tick(along=0.0)             # on the point: 5 cm too far forward
    assert r.m.stage == TURN
    assert out.vx < 0.0 and out.vy == 0.0 and out.wz == 0.0
    out = r.tick(along=-0.10)           # too far back: forward again
    assert r.m.stage == TURN and out.vx > 0.0
    r.tick(along=-0.05)
    assert r.m.stage == LINEUP


def test_stand_back_is_not_used_with_the_tof():
    r = Run(replace(PB, tof_enabled=True))
    r.tick(along=0.30)
    assert r.m.stage == LINEUP          # along-track is ignored with the ToF


def test_wall_on_the_cell_side_is_seen_across_the_lineup_tolerance():
    # The wall face lies 0.46-0.48 m from the line-up point (history
    # 2026-11-25) and the scan drops returns under 0.45 m. From 0.05 m back,
    # within the 0.03 m tolerance either way, it stays in view and under
    # the wall limit of 0.68 m.
    scan_min = P.stairs.scan_min_range_m
    limit = 0.68
    for wall in (0.46, 0.48):
        for err in (-P.align_tol_m, 0.0, P.align_tol_m):
            seen_at = wall + PB.notof_lineup_back_m - err
            assert scan_min < seen_at < limit
    # On the point itself the nearest case falls into the blind zone.
    assert 0.46 - P.align_tol_m < scan_min


# Centring between the sides of the stairs (rails, owner's photos 2026-11-25)

WINDOW = RailWindow(forward_min_m=0.60, forward_max_m=0.90, side_min_m=0.20,
                    side_max_m=0.65, min_hits=5, side_percentile=75.0,
                    width_min_m=0.60, width_max_m=1.05)
RAILS = replace(P, rail_centre=True)


def _rails(offset, half=0.40, riser=None):
    """Scan points of two rails seen from offset m left of their middle."""
    x = np.linspace(0.5, 1.5, 41)
    pts = [np.column_stack([x, np.full_like(x, half - offset)]),
           np.column_stack([x, np.full_like(x, -half - offset)])]
    if riser is not None:
        y = np.linspace(-half - offset, half - offset, 41)
        pts.append(np.column_stack([np.full_like(y, riser), y]))
    return np.vstack(pts)


@pytest.mark.parametrize('offset', [-0.16, 0.0, 0.05, 0.16])
def test_rail_offset_is_the_distance_left_of_the_middle(offset):
    assert rail_offset(_rails(offset), WINDOW) == pytest.approx(offset)


def test_rail_offset_ignores_a_riser_between_the_rails():
    # Body lower than reported: the second riser (0.71 m) is in the slice.
    assert rail_offset(_rails(0.12, riser=0.71), WINDOW) == pytest.approx(
        0.12, abs=0.02)


def test_rail_offset_needs_both_sides_and_a_plausible_width():
    both = _rails(0.0)
    assert rail_offset(both[both[:, 1] > 0], WINDOW) is None    # one side
    assert rail_offset(np.empty((0, 2)), WINDOW) is None
    assert rail_offset(_rails(0.0, half=0.25), WINDOW) is None  # 0.5 m apart
    assert rail_offset(_rails(0.0, half=0.60), WINDOW) is None  # 1.2 m apart


def _to_centre(r):
    for _ in range(P.lineup_settle_ticks + 1):
        r.tick()
        if r.m.stage == CENTRE:
            return
    raise AssertionError(f'stage {r.m.stage}')


def test_centre_sidesteps_to_the_middle_then_confirms():
    r = Run(RAILS)
    _to_centre(r)
    offset = 0.16                       # left of the middle
    for _ in range(100):
        out = r.tick(rail=offset, herr=0.02)
        if r.m.stage != CENTRE:
            break
        assert out.vx == 0.0
        assert out.wz > 0.0             # the crossing direction is held
        assert out.vy <= 0.0            # moving right
        offset += out.vy * DT
    assert r.m.stage == CONFIRM
    assert abs(offset) < RAILS.rail_tol_m
    assert r.m.rail_centred is True
    for _ in range(P.confirm_ticks + 1):
        r.tick(rail=offset)
    assert r.m.stage == SWITCH


def test_centre_is_skipped_when_no_rails_are_seen():
    r = Run(RAILS)
    _to_centre(r)
    for _ in range(int(P.data_timeout_s / DT) + 2):
        out = r.tick(rail=None)
        assert (out.vx, out.vy) == (0.0, 0.0)
    assert r.m.stage == CONFIRM
    assert r.m.rail_centred is False


def test_centre_does_not_believe_a_large_offset():
    r = Run(RAILS)
    _to_centre(r)
    for _ in range(int(P.data_timeout_s / DT) + 2):
        out = r.tick(rail=0.4)
        assert out.vy == 0.0
    assert r.m.stage == CONFIRM
    assert r.m.rail_centred is False


def test_centre_gives_up_when_the_offset_does_not_shrink():
    r = Run(RAILS)
    _to_centre(r)
    for _ in range(int(P.lineup_timeout_s / DT) + 3):
        out = r.tick(rail=0.1)
        if out.finished:
            break
    assert r.m.stage == ABORTED
    assert r.m.error == 'could not centre between the rails'
    assert not r.m.engaged
    assert (out.vx, out.vy, out.wz) == (0.0, 0.0, 0.0)


def test_centre_stands_still_while_the_rails_drop_out():
    r = Run(RAILS)
    _to_centre(r)
    assert r.tick(rail=0.1).vy < 0.0
    out = r.tick(rail=None)
    assert out.vy == 0.0 and r.m.stage == CENTRE
    out = r.tick(rail=0.1, scan_age=5.0)        # stale scan
    assert out.vy == 0.0 and r.m.stage == CENTRE


def test_without_rail_centring_the_stages_are_as_before():
    r = Run()
    for _ in range(P.lineup_settle_ticks + 1):
        r.tick(rail=0.16)
    assert r.m.stage in (CONFIRM, SWITCH)
    assert r.m.rail_centred is None


# Pitch abort held over abort_pitch_hold_s (IMU spikes, owner 2026-11-25).

PH = replace(P, stairs=replace(P.stairs, abort_pitch_hold_s=0.2))


def test_one_pitch_spike_does_not_abort_the_climb():
    r = Run(PH)
    to_climb(r)
    out = r.tick(pitch=1.2)                 # one nonsense sample, 69 deg
    assert not out.finished and r.m.stage == CLIMB
    out = r.tick(pitch=UP)
    assert not out.finished and r.m.stage == CLIMB


def test_held_pitch_still_aborts_the_climb():
    r = Run(PH)
    to_climb(r)
    outs = [r.tick(pitch=1.0) for _ in range(4)]
    # over the limit from the first tick; held 0.2 s on the third
    assert not outs[0].finished and not outs[1].finished
    assert outs[2].finished and 'pitch' in outs[2].error
