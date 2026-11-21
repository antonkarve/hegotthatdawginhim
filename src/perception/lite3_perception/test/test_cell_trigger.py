"""P6 R2: the cell-query trigger (core/cell_trigger.py) on synthetic tracks."""

import math

from lite3_perception.core.cell_trigger import CellTrigger

PITCH = 1.02


def trig(max_q=2):
    return CellTrigger(PITCH, 0.25, 0.15, 0.1, max_q)


def track(points, rate=5.0, t0=0.0):
    """Interpolate (x, y) waypoints at 0.2 m/s, sampled at rate Hz."""
    out, t = [], t0
    for (x0, y0), (x1, y1) in zip(points, points[1:]):
        n = max(1, int(math.hypot(x1 - x0, y1 - y0) / 0.2 * rate))
        for i in range(n):
            f = i / n
            out.append((t, x0 + f * (x1 - x0), y0 + f * (y1 - y0)))
            t += 1.0 / rate
    out.append((t, *points[-1]))
    return out


def run(tr, samples, **kw):
    return [q for t, x, y in samples
            if (q := tr.update(t, x, y, **kw)) is not None]


def test_pass_through_centre_queries_at_radius():
    tr = trig()
    qs = run(tr, track([(-0.5, 1.02), (1.5, 1.02), (2.6, 1.02)]))
    centre = [q for q in qs if q.cell == (1, 1)]
    assert len(centre) == 1 and centre[0].reason == 'centre'
    assert 0.2 <= centre[0].distance_m <= 0.25


def test_blocked_centre_queries_once_at_closest_approach():
    # Passes 0.35 m from the centre of (1, 1): never within 0.25 m.
    tr = trig()
    samples = track([(1.02 - 0.5, 1.37), (1.02 + 0.5, 1.37),
                     (2.0, 1.37)])
    qs = [q for q in run(tr, samples) if q.cell == (1, 1)]
    assert len(qs) == 1 and qs[0].reason == 'closest'
    assert abs(qs[0].distance_m - 0.35) < 0.02
    # Frames from the moment of the minimum, not the end of the pass.
    t_min = min(samples, key=lambda s: math.hypot(s[1] - 1.02,
                                                  s[2] - 1.02))[0]
    assert abs(qs[0].t - t_min) <= 0.25


def test_retreat_fires_before_leaving():
    # Enter, approach to 0.3 m, then back off 0.15 m without leaving.
    tr = trig()
    samples = track([(1.02, 0.6), (1.02, 0.72), (1.02, 0.57)])
    qs = run(tr, samples)
    assert len(qs) == 1 and qs[0].reason == 'closest'


def test_no_query_outside_inner_region():
    # Along the boundary strip, within 0.15 m of the edge of cells.
    tr = trig()
    assert run(tr, track([(0.0, 0.45), (3.0, 0.45)])) == []


def test_one_query_per_pass_and_max_per_cell():
    tr = trig(max_q=2)
    pts = [(-0.5, 0.0), (0.0, 0.0), (0.0, 0.3), (0.0, 0.0), (-0.6, 0.0)]
    # One pass: centre visited twice, still one query.
    assert len([q for q in run(tr, track(pts)) if q.cell == (0, 0)]) == 1
    # Two more passes, cell unresolved: only one more query (max 2).
    t0 = 100.0
    for _ in range(2):
        run(tr, track(pts, t0=t0))
        t0 += 100.0
    assert tr.queries[(0, 0)] == 2


def test_resolved_cell_not_queried_again():
    tr = trig()
    pts = [(-0.6, 0.0), (0.0, 0.0), (-0.6, 0.0)]
    assert len(run(tr, track(pts))) == 1
    assert run(tr, track(pts, t0=50.0), resolved=lambda c: True) == []


def test_mission_state_blocks_by_frame_time():
    tr = trig()
    pts = [(-0.6, 0.0), (0.0, 0.0), (-0.6, 0.0)]
    blocked = run(tr, track(pts), allowed=lambda t: False)
    assert blocked == [] and tr.queries.get((0, 0), 0) == 0
    # The next pass, allowed, queries (the first one was never sent).
    assert len(run(tr, track(pts, t0=50.0))) == 1


def test_abandon_drops_the_pass_without_a_query():
    from lite3_perception.core.cell_trigger import CellTrigger
    tr = CellTrigger(1.02, 0.25, 0.15, 0.1, 2)
    assert tr.update(0.0, 0.3, 0.0) is None          # pass of (0, 0) begins
    assert tr.current is not None
    tr.abandon()
    assert tr.current is None
    assert tr.update(1.0, 2.04, 0.3) is None         # no closest-approach query
    assert tr.queries == {}
