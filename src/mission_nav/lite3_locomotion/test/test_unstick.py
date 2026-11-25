"""Stuck-turn detection and the escape step (core/unstick.py)."""

import math

from lite3_locomotion.core.unstick import (
    BLOCKED, choose_escape, EscapeMove, FORWARD, free_travel, LEFT,
    ProgressWatch, REPEATED, RIGHT, TurnStallDetector, UnstickParams)

P = UnstickParams(
    turn_min_rps=0.05, translate_max_mps=0.02,
    blocked_window_s=3.0, blocked_min_turn_rad=0.5, blocked_max_ratio=0.3,
    repeat_window_s=20.0, repeat_turns=3, turn_gap_s=0.5,
    body_length_m=0.57, body_width_m=0.39, margin_m=0.05,
    escape_distance_m=0.2, escape_min_m=0.08, escape_speed_mps=0.1,
    escape_timeout_s=4.0, stop_clearance_m=0.02)
DT = 0.05


def run(det, t0, seconds, cmd, yaw_rate, yaw0):
    """Feed constant commands; heading changes at yaw_rate."""
    t, yaw, out = t0, yaw0, []
    for _ in range(int(round(seconds / DT))):
        t += DT
        yaw += yaw_rate * DT
        r = det.update(t, cmd, yaw)
        if r:
            out.append((t, r))
    return t, yaw, out


def wall(x0, x1, y0, y1, step=0.02):
    """Points along a straight segment."""
    n = max(2, int(math.hypot(x1 - x0, y1 - y0) / step))
    return [(x0 + (x1 - x0) * i / n, y0 + (y1 - y0) * i / n)
            for i in range(n + 1)]


def test_turn_that_turns_is_not_stuck():
    det = TurnStallDetector(P)
    _, _, out = run(det, 0.0, 8.0, (0.0, 0.0, 0.4), 0.4, 0.0)
    assert out == []


def test_blocked_turn():
    det = TurnStallDetector(P)
    _, _, out = run(det, 0.0, 3.0, (0.0, 0.0, 0.4), 0.0, 0.0)
    assert out and out[0][1] == BLOCKED
    # 0.5 rad commanded at 0.4 rad/s: about 1.25 s
    assert 1.2 <= out[0][0] <= 1.5


def test_slow_turn_counts_as_blocked():
    det = TurnStallDetector(P)
    _, _, out = run(det, 0.0, 3.0, (0.0, 0.0, 0.4), 0.08, 0.0)
    assert out and out[0][1] == BLOCKED


def test_turn_against_the_command_is_no_progress():
    det = TurnStallDetector(P)
    _, _, out = run(det, 0.0, 3.0, (0.0, 0.0, 0.4), -0.2, 0.0)
    assert out and out[0][1] == BLOCKED


def test_turn_while_driving_is_not_on_the_spot():
    det = TurnStallDetector(P)
    _, _, out = run(det, 0.0, 5.0, (0.2, 0.0, 0.4), 0.0, 0.0)
    assert out == []


def test_repeated_short_turns():
    # run2, 25 Nov: short turns each stopped by Nav2, no translation
    det = TurnStallDetector(P)
    t, yaw, found = 0.0, 0.0, []
    for _ in range(4):
        t, yaw, out = run(det, t, 1.0, (0.0, 0.0, 0.15), 0.15, yaw)
        found += out
        t, yaw, out = run(det, t, 3.0, (0.0, 0.0, 0.0), 0.0, yaw)
        found += out
    assert found and found[0][1] == REPEATED
    # on the third turn
    assert 8.0 <= found[0][0] <= 9.1


def test_turns_with_driving_between_are_normal():
    det = TurnStallDetector(P)
    t, yaw, found = 0.0, 0.0, []
    for _ in range(4):
        t, yaw, out = run(det, t, 1.0, (0.0, 0.0, 0.3), 0.3, yaw)
        found += out
        t, yaw, out = run(det, t, 2.0, (0.25, 0.0, 0.0), 0.0, yaw)
        found += out
    assert found == []


def test_two_turns_are_not_repeated():
    # a face-target spin, then the turn back (run2's first two turns)
    det = TurnStallDetector(P)
    t, yaw, a = run(det, 0.0, 4.0, (0.0, 0.0, 0.4), 0.4, 0.0)
    t, yaw, b = run(det, t, 6.0, (0.0, 0.0, -0.4), -0.4, yaw)
    assert a + b == []


def test_reset_forgets():
    det = TurnStallDetector(P)
    t, yaw, _ = run(det, 0.0, 1.0, (0.0, 0.0, 0.4), 0.0, 0.0)
    det.reset()
    _, _, out = run(det, t, 1.0, (0.0, 0.0, 0.4), 0.0, yaw)
    assert out == []


def test_heading_wraps():
    det = TurnStallDetector(P)
    _, _, out = run(det, 0.0, 6.0, (0.0, 0.0, 0.4), 0.4, math.pi - 0.3)
    assert out == []


def test_free_travel():
    # half length 0.285 + 0.05, half width 0.195 + 0.05
    pts = wall(0.6, 0.6, -1.0, 1.0)
    assert abs(free_travel(pts, FORWARD, P, 5.0) - (0.6 - 0.335)) < 1e-6
    assert free_travel(pts, LEFT, P, 5.0) == 5.0
    side = wall(-1.0, 1.0, 0.4, 0.4)
    assert abs(free_travel(side, LEFT, P, 5.0) - (0.4 - 0.245)) < 1e-6
    # a point beside the body, not in the path, does not count
    assert free_travel([(0.0, 0.5)], FORWARD, P, 5.0) == 5.0
    # touching: zero
    assert free_travel([(0.2, 0.22)], LEFT, P, 5.0) == 0.0


def test_escape_prefers_forward():
    behind = wall(-0.34, -0.34, -1.0, 1.0)
    d, dist, _ = choose_escape(behind, P)
    assert (d, dist) == (FORWARD, 0.2)


def test_escape_sideways_when_forward_is_blocked():
    # walls ahead and behind; more room on the right
    pts = wall(0.4, 0.4, -2, 2) + wall(-0.34, -0.34, -2, 2) + \
        wall(-1, 1, 0.3, 0.3) + wall(-1, 1, -0.9, -0.9)
    d, dist, room = choose_escape(pts, P)
    assert d == RIGHT and dist == 0.2
    assert dict(room)[LEFT] < 0.1


def test_escape_short_step():
    # 0.1 m of room at most, on the left
    pts = wall(0.4, 0.4, -2, 2) + wall(-1, 1, 0.345, 0.345) + \
        wall(-1, 1, -0.25, -0.25) + wall(-0.36, -0.36, -2, 2)
    d, dist, _ = choose_escape(pts, P)
    assert d == LEFT and abs(dist - 0.1) < 1e-6


def test_no_escape():
    pts = wall(0.36, 0.36, -2, 2) + wall(-1, 1, 0.26, 0.26) + \
        wall(-1, 1, -0.26, -0.26) + wall(-0.36, -0.36, -2, 2)
    assert choose_escape(pts, P) is None


def test_back_when_a_keepout_covers_the_front():
    # Run2, 25 Nov: keepout cells over the robot's front, walls at the sides
    ahead = [(x / 100.0, y / 100.0) for x in range(25, 120, 5)
             for y in range(-60, 61, 5)]
    pts = ahead + wall(-1, 1, 0.3, 0.3) + wall(-1, 1, -0.3, -0.3)
    d, dist, room = choose_escape(pts, P)
    assert (d, dist) == ('back', 0.2)
    assert dict(room)[FORWARD] == 0.0


def test_escape_move_ends_on_distance():
    m = EscapeMove(LEFT, 0.2, 0.0, (1.0, 1.0), P)
    assert m.step(0.1, (1.0, 1.05), []) == (0.0, 0.1, 0.0)
    assert m.step(0.2, (1.0, 1.2), []) == (0.0, 0.0, 0.0)
    assert m.result == 'done'


def test_escape_move_times_out():
    m = EscapeMove(FORWARD, 0.2, 0.0, (0.0, 0.0), P)
    assert m.step(1.0, (0.0, 0.0), []) == (0.1, 0.0, 0.0)
    assert m.step(4.5, (0.0, 0.0), []) == (0.0, 0.0, 0.0)
    assert m.result == 'timeout'


def test_escape_move_stops_at_an_obstacle():
    m = EscapeMove(FORWARD, 0.2, 0.0, (0.0, 0.0), P)
    assert m.step(0.5, (0.05, 0.0), wall(0.35, 0.35, -1, 1)) == \
        (0.0, 0.0, 0.0)
    assert m.result == 'blocked'


def test_escape_move_without_odometry_uses_time():
    m = EscapeMove(FORWARD, 0.2, 0.0, None, P)
    assert m.step(1.0, None, None) == (0.1, 0.0, 0.0)
    assert m.step(2.1, None, None) == (0.0, 0.0, 0.0)
    assert m.result == 'done'


def test_progress_watch():
    w = ProgressWatch(20.0, 0.1, 0.3)
    assert not w.update(0.0, (0.0, 0.0), 0.0)
    assert not w.update(19.0, (0.05, 0.0), 0.2)
    assert w.update(20.0, (0.05, 0.0), 0.2)
    # moving resets it
    assert not w.update(21.0, (0.2, 0.0), 0.2)
    assert not w.update(40.0, (0.25, 0.0), 0.2)
    assert w.update(41.0, (0.25, 0.0), 0.2)
    # turning resets it
    assert not w.update(42.0, (0.25, 0.0), 0.6)
    assert not w.update(61.0, (0.25, 0.0), 0.6)
    w.reset()
    assert not w.update(100.0, (0.25, 0.0), 0.6)
    assert not w.update(119.0, (0.25, 0.0), 0.6)


def test_progress_watch_heading_wraps():
    w = ProgressWatch(20.0, 0.1, 0.3)
    w.update(0.0, (0.0, 0.0), math.pi - 0.05)
    assert w.update(20.0, (0.0, 0.0), -math.pi + 0.05)
