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


def ntrig(max_q=2, radius=0.75):
    return CellTrigger(PITCH, 0.25, 0.05, 0.1, max_q, radius)


def run_both(tr, samples):
    out = []
    for t, x, y in samples:
        q = tr.update(t, x, y)
        if q is not None:
            out.append(q)
        out += tr.update_neighbours(t, x, y)
    return out


def test_unentered_cell_queried_at_closest_approach_from_its_neighbour():
    """A cell passed alongside, never entered, is queried once."""
    tr = ntrig()
    qs = run_both(tr, track([(-0.4, 0.3), (0.4, 0.3), (1.0, 0.0)]))
    side = [q for q in qs if q.cell == (0, 1)]
    assert len(side) == 1 and side[0].reason == 'neighbour'
    assert abs(side[0].distance_m - (PITCH - 0.3)) < 0.03
    assert side[0].pass_id == -1
    assert all(q.cell != (0, -1) for q in qs)       # 1.32 m away


def test_entered_cell_gets_no_neighbour_query():
    """Walking into a cell uses its own pass, not a neighbour pass."""
    tr = ntrig()
    qs = run_both(tr, track([(0.0, 0.0), (0.0, 1.02), (0.0, 2.04)]))
    assert [q.reason for q in qs if q.cell == (0, 1)] == ['centre']
    assert all(q.reason != 'neighbour' for q in qs if q.cell[0] == 0)


def test_leaving_a_cell_into_its_edge_band_is_no_second_query():
    """Inner region, then the edge band of the same cell: one query."""
    tr = ntrig()
    qs = run_both(tr, track([(0.0, 0.0), (0.0, 0.48), (0.3, 0.48),
                             (0.0, 0.0)]))
    assert [q for q in qs if q.cell == (0, 0)] and \
        all(q.reason != 'neighbour' for q in qs if q.cell == (0, 0))


def test_neighbour_queries_respect_limits_and_switch():
    """Off by default; max per cell, resolved cells and states respected."""
    samples = track([(-0.4, 0.3), (0.4, 0.3)])
    off = CellTrigger(PITCH, 0.25, 0.05, 0.1, 2)
    assert not [q for t, x, y in samples
                for q in off.update_neighbours(t, x, y)]
    tr = ntrig(max_q=1)
    tr.queries[(0, 1)] = 1
    assert all(q.cell != (0, 1) for q in run_both(tr, samples))
    tr = ntrig()
    got = [q for t, x, y in samples for q in tr.update_neighbours(
        t, x, y, resolved=lambda c: c == (0, 1))]
    assert all(q.cell != (0, 1) for q in got)
    tr = ntrig()
    got = [q for t, x, y in samples for q in tr.update_neighbours(
        t, x, y, allowed=lambda t: False)]
    assert not got


def test_refund_frees_a_query():
    """A query that sent nothing does not count against the cell."""
    tr = ntrig(max_q=1)
    tr.queries[(0, 1)] = 1
    tr.refund((0, 1))
    qs = run_both(tr, track([(-0.4, 0.3), (0.4, 0.3), (1.0, 0.0)]))
    assert [q.reason for q in qs if q.cell == (0, 1)] == ['neighbour']
    tr.refund((5, 5))
    assert (5, 5) not in tr.queries
