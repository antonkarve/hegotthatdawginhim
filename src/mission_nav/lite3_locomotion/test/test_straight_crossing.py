"""Tests for core/straight_crossing.py (plan P5 task 2, gate G1)."""

import math

from lite3_locomotion.core.straight_crossing import (
    ABORTED, BACKOFF, DONE, GO, Inputs, REQ_CROSSING_GAIT, REQ_NORMAL_GAIT,
    RETURN, STALLED, StraightCrossing, StraightParams, SWITCH, TURN,
    WALL_AHEAD)
import pytest

DT = 0.1
P = StraightParams(
    speed_mps=0.10, heading_gain=1.5, max_turn_rps=0.4, go_max_turn_rps=0.1,
    turn_tol_rad=0.05, align_tol_m=0.03, align_gain=1.0,
    align_speed_mps=0.08, arrive_tol_m=0.02, turn_timeout_s=30.0,
    timeout_s=120.0, max_heading_error_rad=0.2, max_pitch_rad=0.5,
    stall_s=5.0, stall_progress_m=0.02, backoff_m=0.0,
    backoff_speed_mps=0.05, stop_hold_s=1.5, gait_settle_s=2.5,
    request_timeout_s=5.0, use_gait=True)


class Sim:
    """A robot that does what it is told, with optional faults."""

    def __init__(self, machine, x=0.0, y=0.0, yaw=0.0, wall_x=None,
                 refuse=None, pitch_at=None, silent=()):
        self.m, self.x, self.y, self.yaw = machine, x, y, yaw
        self.t = 0.0
        self.wall_x = wall_x            # the robot cannot pass this x
        self.refuse = refuse or {}
        self.pitch_at = pitch_at        # (x from, pitch)
        self.silent = silent            # requests never answered
        self.replies = {}
        self.requests = []              # (t, name)
        self.log = []                   # (stage, vx, vy, wz, x, y, yaw)

    def run(self, limit_s=300.0):
        while self.t < limit_s:
            pitch = 0.0
            if self.pitch_at and self.x >= self.pitch_at[0]:
                pitch = self.pitch_at[1]
            out = self.m.step(Inputs(self.t, self.x, self.y, self.yaw, pitch,
                                     self.replies))
            self.replies = {}
            for name in out.requests:
                self.requests.append((self.t, name))
                if name not in self.silent:
                    self.replies[name] = (name not in self.refuse,
                                          self.refuse.get(name, ''))
            self.log.append((out.stage, out.vx, out.vy, out.wz, self.x,
                             self.y, self.yaw))
            if out.finished:
                return out
            c, s = math.cos(self.yaw), math.sin(self.yaw)
            nx = self.x + (c * out.vx - s * out.vy) * DT
            ny = self.y + (s * out.vx + c * out.vy) * DT
            if self.wall_x is None or nx <= self.wall_x:
                self.x, self.y = nx, ny
            self.yaw += out.wz * DT
            self.t += DT
        raise AssertionError('crossing did not finish')

    def stages(self):
        out = []
        for row in self.log:
            if not out or out[-1] != row[0]:
                out.append(row[0])
        return out


def test_straight_terrain_crossing_in_the_crossing_gait():
    # From the centre of the cell before, 2.04 m to the cell after.
    sim = Sim(StraightCrossing(P, [(0.0, 0.0), (2.04, 0.0)], 0.0),
              x=0.05, y=0.10, yaw=0.6)
    out = sim.run()
    assert out.success and out.error == ''
    assert sim.stages() == [TURN, SWITCH, GO, RETURN, DONE]
    assert [n for _, n in sim.requests] == [REQ_CROSSING_GAIT,
                                            REQ_NORMAL_GAIT]
    assert sim.x == pytest.approx(2.04, abs=0.03)
    assert abs(sim.y) < 0.04
    assert out.progress_m == pytest.approx(2.04, abs=0.03)
    go = [r for r in sim.log if r[0] == GO]
    # Steady speed, no sideways command, turn rate capped while walking.
    assert all(r[1] in (0.0, P.speed_mps) for r in go)
    assert all(r[2] == 0.0 for r in go)
    assert all(abs(r[3]) <= P.go_max_turn_rps + 1e-9 for r in go)
    # Onto the line before the gait changes.
    first_switch = next(r for r in sim.log if r[0] == SWITCH)
    assert abs(first_switch[5]) < P.align_tol_m
    assert abs(first_switch[6]) < P.turn_tol_rad


def test_gait_is_requested_only_after_standing_still_and_walk_waits():
    sim = Sim(StraightCrossing(P, [(0.0, 0.0), (2.04, 0.0)], 0.0))
    sim.run()
    switch = [i for i, r in enumerate(sim.log) if r[0] == SWITCH]
    t_request = sim.requests[0][0]
    assert t_request - switch[0] * DT >= P.stop_hold_s - 1e-6
    t_go = next(i for i, r in enumerate(sim.log) if r[0] == GO) * DT
    assert t_go - t_request >= P.gait_settle_s - DT
    assert all(sim.log[i][1:4] == (0.0, 0.0, 0.0) for i in switch)
    back = [i for i, r in enumerate(sim.log) if r[0] == RETURN]
    assert all(sim.log[i][1:4] == (0.0, 0.0, 0.0) for i in back)
    assert sim.requests[1][0] - back[0] * DT >= P.stop_hold_s - 1e-6


def test_turn_inside_a_terrain_cell():
    # In along +x, a left turn at the terrain cell's centre, out along +y.
    route = [(0.0, 0.0), (1.02, 0.0), (1.02, 1.02)]
    sim = Sim(StraightCrossing(P, route, 0.0))
    out = sim.run()
    assert out.success
    assert sim.stages() == [SWITCH, GO, TURN, GO, RETURN, DONE]
    assert (sim.x, sim.y) == pytest.approx((1.02, 1.02), abs=0.04)
    assert sim.yaw == pytest.approx(math.pi / 2, abs=0.1)
    assert out.progress_m == pytest.approx(2.04, abs=0.05)
    # The turn is made standing at the centre, in one gait throughout.
    turn2 = [r for r in sim.log[10:] if r[0] == TURN and r[4] > 0.5]
    assert turn2 and all(r[1] == 0.0 for r in turn2)
    assert all(math.hypot(r[4] - 1.02, r[5]) < 0.06 for r in turn2)
    assert [n for _, n in sim.requests] == [REQ_CROSSING_GAIT,
                                            REQ_NORMAL_GAIT]


def test_two_legs_in_line_are_walked_without_stopping():
    route = [(0.0, 0.0), (1.02, 0.0), (2.04, 0.0)]
    sim = Sim(StraightCrossing(P, route, 0.0))
    assert sim.run().success
    assert sim.stages() == [SWITCH, GO, RETURN, DONE]
    # No stop at the point between the legs: full speed on every tick
    # after the one that starts the walk.
    go = [r for r in sim.log if r[0] == GO]
    assert all(r[1] == P.speed_mps for r in go[1:])


def test_curtain_push_without_gait_change():
    p = StraightParams(**{**P.__dict__, 'use_gait': False, 'speed_mps': 0.15})
    sim = Sim(StraightCrossing(p, [(0.0, 0.0), (1.02, 0.0)], 0.0))
    out = sim.run()
    assert out.success and sim.requests == []
    assert sim.stages() == [GO, DONE]
    assert sim.x == pytest.approx(1.02, abs=0.03)


def test_wall_taken_for_a_curtain_backs_off_and_fails():
    p = StraightParams(**{**P.__dict__, 'use_gait': False, 'stall_s': 2.0,
                          'backoff_m': 0.1})
    sim = Sim(StraightCrossing(p, [(0.0, 0.0), (1.02, 0.0)], 0.0),
              wall_x=0.30)
    out = sim.run()
    assert not out.success and out.error == STALLED
    assert sim.stages() == [GO, BACKOFF, ABORTED]
    assert sim.x == pytest.approx(0.20, abs=0.02)
    pushing = [r for r in sim.log if r[0] == GO and r[4] > 0.29]
    assert len(pushing) * DT < p.stall_s + 0.6


def test_stall_without_backoff_aborts_where_it_stands():
    sim = Sim(StraightCrossing(P, [(0.0, 0.0), (2.04, 0.0)], 0.0),
              wall_x=0.50)
    out = sim.run()
    assert out.error == STALLED and sim.stages()[-1] == ABORTED
    assert sim.x == pytest.approx(0.50, abs=0.02)
    assert sim.m.engaged


def test_pitch_and_heading_abort_with_zero_velocity():
    sim = Sim(StraightCrossing(P, [(0.0, 0.0), (2.04, 0.0)], 0.0),
              pitch_at=(0.6, 0.7))
    out = sim.run()
    assert out.error == 'pitch'
    assert sim.log[-1][1:4] == (0.0, 0.0, 0.0)
    # Knocked off its heading while walking.
    machine = StraightCrossing(P, [(0.0, 0.0), (2.04, 0.0)], 0.0)
    t = 0.0
    while machine.stage != GO:
        t += DT
        machine.step(Inputs(t, 0.0, 0.0, 0.0, 0.0,
                            {REQ_CROSSING_GAIT: (True, '')}))
    out = machine.step(Inputs(t + DT, 0.3, 0.0, 0.5))
    assert out.finished and out.error == 'heading error'
    assert (out.vx, out.vy, out.wz) == (0.0, 0.0, 0.0)


def test_refused_or_unanswered_gait_request_aborts_before_moving():
    sim = Sim(StraightCrossing(P, [(0.0, 0.0), (2.04, 0.0)], 0.0),
              refuse={REQ_CROSSING_GAIT: 'not_stopped'})
    out = sim.run()
    assert out.error == 'crossing_gait refused: not_stopped'
    assert sim.x == 0.0
    sim = Sim(StraightCrossing(P, [(0.0, 0.0), (2.04, 0.0)], 0.0),
              silent=(REQ_CROSSING_GAIT,))
    out = sim.run()
    assert out.error == 'crossing_gait: no reply' and sim.x == 0.0


def test_timeout_and_turn_timeout():
    p = StraightParams(**{**P.__dict__, 'timeout_s': 10.0})
    out = Sim(StraightCrossing(p, [(0.0, 0.0), (2.04, 0.0)], 0.0)).run()
    assert out.error == 'timeout'
    p = StraightParams(**{**P.__dict__, 'turn_timeout_s': 1.0})
    out = Sim(StraightCrossing(p, [(0.0, 0.0), (2.04, 0.0)], 0.0),
              yaw=3.0).run()
    assert out.error == 'could not turn onto the line'


def test_bad_routes_are_refused():
    with pytest.raises(ValueError):
        StraightCrossing(P, [(0.0, 0.0)], 0.0)
    with pytest.raises(ValueError):
        StraightCrossing(P, [(0.0, 0.0), (0.0, 0.0)], 0.0)


def test_curtain_push_into_a_terrain_cell_stays_in_the_terrain_gait():
    # A terrain cell is assumed behind every curtain (owner, 2026-11-25):
    # terrain gait before the push, and no normal gait at its end.
    p = StraightParams(**{**P.__dict__, 'return_gait': False})
    sim = Sim(StraightCrossing(p, [(0.0, 0.0), (1.02, 0.0)], 0.0))
    out = sim.run()
    assert out.success
    assert sim.stages() == [SWITCH, GO, DONE]
    assert [n for _, n in sim.requests] == [REQ_CROSSING_GAIT]
    assert sim.x == pytest.approx(1.02, abs=0.03)
    assert sim.m.engaged


def _to_go(params):
    machine = StraightCrossing(params, [(0.0, 0.0), (2.04, 0.0)], 0.0)
    t = 0.0
    while machine.stage != GO:
        t += DT
        machine.step(Inputs(t, 0.0, 0.0, 0.0, 0.0,
                            {REQ_CROSSING_GAIT: (True, '')}))
    return machine, t


def test_pitch_spike_shorter_than_the_hold_is_ignored():
    # One nonsense IMU sample (owner, 2026-11-25) must not abort a crossing.
    from dataclasses import replace
    machine, t = _to_go(replace(P, pitch_hold_s=0.2))
    out = machine.step(Inputs(t + DT, 0.1, 0.0, 0.0, 0.9))
    assert out.error == '' and machine.stage == GO
    out = machine.step(Inputs(t + 2 * DT, 0.11, 0.0, 0.0, 0.0))
    assert out.error == '' and machine.stage == GO


def test_sustained_pitch_aborts_after_the_hold():
    from dataclasses import replace
    machine, t = _to_go(replace(P, pitch_hold_s=0.2))
    errors = []
    for k in range(1, 5):
        errors.append(machine.step(
            Inputs(t + k * DT, 0.1, 0.0, 0.0, 0.7)).error)
    # over the limit from k = 1; held 0.2 s at k = 3
    assert errors[:2] == ['', ''] and errors[2] == 'pitch'


class RefuseFirst(dict):
    """Refuse a request the first n times only."""

    def __init__(self, name, err, n):
        super().__init__()
        self.name, self.err, self.left = name, err, n

    def __bool__(self):
        return True

    def __contains__(self, key):
        return key == self.name and self.left > 0

    def get(self, key, default=''):
        if key == self.name and self.left > 0:
            self.left -= 1
            return self.err
        return default


def test_normal_gait_refused_while_settling_is_retried():
    # Run4, 25 Nov: the robot was still settling after the crossing.
    from dataclasses import replace
    sim = Sim(StraightCrossing(replace(P, gait_retries=3, gait_retry_s=1.0),
                               [(0.0, 0.0), (1.0, 0.0)], 0.0),
              refuse=RefuseFirst(REQ_NORMAL_GAIT, 'not_stopped', 2))
    out = sim.run()
    assert out.success
    times = [t for t, n in sim.requests if n == REQ_NORMAL_GAIT]
    assert len(times) == 3
    assert times[1] - times[0] == pytest.approx(1.0, abs=0.15)


def test_normal_gait_refused_too_often_aborts():
    from dataclasses import replace
    sim = Sim(StraightCrossing(replace(P, gait_retries=2, gait_retry_s=1.0),
                               [(0.0, 0.0), (1.0, 0.0)], 0.0),
              refuse={REQ_NORMAL_GAIT: 'not_stopped'})
    out = sim.run()
    assert not out.success and out.error == 'normal_gait refused: not_stopped'
    assert len([1 for _, n in sim.requests if n == REQ_NORMAL_GAIT]) == 3


def test_other_refusals_are_not_retried():
    from dataclasses import replace
    sim = Sim(StraightCrossing(replace(P, gait_retries=3),
                               [(0.0, 0.0), (1.0, 0.0)], 0.0),
              refuse={REQ_NORMAL_GAIT: 'code_not_allowed'})
    out = sim.run()
    assert out.error == 'normal_gait refused: code_not_allowed'
    assert len([1 for _, n in sim.requests if n == REQ_NORMAL_GAIT]) == 1


PW = StraightParams(**{**P.__dict__, 'use_gait': False, 'wall_front_m': 0.30,
                       'wall_hold_s': 0.3, 'wall_max_pitch_rad': 0.15})


def _walk(p, route, wall_x=None, ahead=None, pitch=0.0, limit_s=60.0):
    """Walk a route along +x; ahead(x) gives the scan's free distance."""
    m = StraightCrossing(p, route, 0.0)
    x, t = route[0][0], 0.0
    while t < limit_s:
        a = ahead(x) if ahead else (None if wall_x is None else wall_x - x)
        out = m.step(Inputs(t, x, 0.0, 0.0, pitch, {}, a))
        if out.finished:
            return out, x
        x += out.vx * DT
        t += DT
    raise AssertionError('crossing did not finish')


def test_wall_before_the_end_of_the_leg_stops_the_crossing():
    """Run9, 2026-11-26: 0.70 m to walk, a wall 0.94 m ahead."""
    out, x = _walk(PW, [(0.0, 0.0), (1.02, 0.0)], wall_x=0.32 + 0.94)
    assert not out.success and out.error == WALL_AHEAD
    # Stopped as soon as the room was short: far from the wall.
    assert x < 0.1
    assert (0.32 + 0.94) - x - 0.285 > 0.5


def test_wall_beyond_the_next_cell_centre_does_not_stop_it():
    # The far wall of the cell the leg ends in: 0.51 m past its centre.
    out, x = _walk(PW, [(0.0, 0.0), (1.02, 0.0)], wall_x=1.02 + 0.51)
    assert out.success and x == pytest.approx(1.0, abs=0.03)


def test_wall_inside_the_minimum_range_stops_it():
    # The tracker's upper bound (0.45 m) with 0.4 m still to walk.
    out, x = _walk(PW, [(0.0, 0.0), (1.02, 0.0)],
                   ahead=lambda x: None if x < 0.6 else 0.45)
    assert out.error == WALL_AHEAD and x == pytest.approx(0.63, abs=0.03)


def test_wall_check_needs_the_hold_and_a_level_robot():
    # One short scan: not enough.
    seen = []

    def blip(x):
        seen.append(x)
        return 0.5 if len(seen) == 20 else 3.0
    out, _ = _walk(PW, [(0.0, 0.0), (1.02, 0.0)], ahead=blip)
    assert out.success
    # Pitched on a tile: the slice is tilted, no check.
    out, _ = _walk(PW, [(0.0, 0.0), (1.02, 0.0)], ahead=lambda x: 0.5,
                   pitch=0.3)
    assert out.success


def test_wall_check_counts_the_legs_straight_on_and_is_off_by_default():
    # Two legs straight on, 2.04 m: a wall 1.5 m ahead is in the way.
    route = [(0.0, 0.0), (1.02, 0.0), (2.04, 0.0)]
    out, x = _walk(PW, route, wall_x=1.5)
    assert out.error == WALL_AHEAD and x < 0.1
    off = StraightParams(**{**P.__dict__, 'use_gait': False})
    out, _ = _walk(off, [(0.0, 0.0), (1.02, 0.0)], ahead=lambda x: 0.45)
    assert out.success


PT = StraightParams(**{**P.__dict__, 'tilt_on_rad': 0.26, 'tilt_off_rad': 0.17,
                       'extend_max_m': 1.02, 'level_m': 0.3})


def _tile(p, route, tile, limit_s=200.0):
    """Walk +x; tile = (from, to) in x: pitched at its edges, level on top."""
    m = StraightCrossing(p, route, 0.0)
    x, t, replies, reqs = route[0][0], 0.0, {}, []

    def pitch(x):
        if tile is None:
            return 0.0
        a, b = tile
        if a - 0.15 <= x < a + 0.15:
            return -0.45            # nose up: climbing on
        if b - 0.15 <= x < b + 0.15:
            return 0.45             # nose down: coming off
        return 0.07 if a <= x < b else 0.0
    while t < limit_s:
        out = m.step(Inputs(t, x, 0.0, 0.0, pitch(x), replies))
        replies = {name: (True, '') for name in out.requests}
        reqs += out.requests
        if out.finished:
            return out, x, reqs
        x += out.vx * DT
        t += DT
    raise AssertionError('crossing did not finish')


def test_flat_crossing_ends_at_the_end_of_the_route():
    out, x, reqs = _tile(PT, [(0.0, 0.0), (2.04, 0.0)], None)
    assert out.success and not out.kept_gait
    assert x == pytest.approx(2.02, abs=0.03)
    assert reqs == [REQ_CROSSING_GAIT, REQ_NORMAL_GAIT]


def test_tile_inside_the_route_is_crossed_as_before():
    out, x, reqs = _tile(PT, [(0.0, 0.0), (2.04, 0.0)], (0.6, 1.5))
    assert out.success and not out.kept_gait
    assert x == pytest.approx(2.02, abs=0.03)
    assert reqs[-1] == REQ_NORMAL_GAIT


def test_run11_tile_one_cell_on_is_walked_off_before_the_normal_gait():
    """The route ends at 2.04 m, on top of a tile from 1.6 m to 2.6 m."""
    out, x, reqs = _tile(PT, [(0.0, 0.0), (2.04, 0.0)], (1.6, 2.6))
    assert out.success and not out.kept_gait
    # Down at about 2.75 m, then 0.3 m further on level floor.
    assert x == pytest.approx(3.05, abs=0.06)
    assert out.extended_m == pytest.approx(1.0, abs=0.08)
    assert reqs == [REQ_CROSSING_GAIT, REQ_NORMAL_GAIT]


def test_still_up_at_the_limit_keeps_the_terrain_gait():
    """A tile longer than the extension: in doubt, no normal gait."""
    out, x, reqs = _tile(PT, [(0.0, 0.0), (2.04, 0.0)], (1.6, 9.0))
    assert out.success and out.kept_gait
    assert x == pytest.approx(2.04 + 1.02, abs=0.05)
    assert reqs == [REQ_CROSSING_GAIT]


def test_gait_first_switches_before_turning_onto_the_line():
    p = StraightParams(**{**PT.__dict__, 'gait_first': True})
    m = StraightCrossing(p, [(0.0, 0.0), (1.02, 0.0)], 0.0)
    assert m.stage == SWITCH
    # Standing 0.1 m off the line and 0.4 rad off the heading.
    x, y, yaw, t, replies, stages = 0.0, 0.10, 0.4, 0.0, {}, []
    while t < 120.0:
        out = m.step(Inputs(t, x, y, yaw, 0.0, replies))
        replies = {name: (True, '') for name in out.requests}
        if not stages or stages[-1] != out.stage:
            stages.append(out.stage)
        if out.finished:
            break
        c, s = math.cos(yaw), math.sin(yaw)
        x += (c * out.vx - s * out.vy) * DT
        y += (s * out.vx + c * out.vy) * DT
        yaw += out.wz * DT
        t += DT
    assert out.success
    assert stages[:3] == [SWITCH, TURN, GO]
