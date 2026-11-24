"""P6: hints and attention requests (core/hints.py), frames and open view."""

import math

import cv2
from lite3_perception.core.frames import (
    choose_frame, first_occupied, make_grid, OccGrid, RateRing, view_is_open)
from lite3_perception.core.hints import (
    FeatureSighting, HintTracker, Requests, second_view_cells)
import numpy as np

PITCH = 1.02


def tracker(rate=2.0):
    return HintTracker(PITCH, 3, 2.0, rate, 0.6, 0.15)


def feed(tr, sightings):
    return [h for s in sightings if (h := tr.add(s, s.t)) is not None]


def test_stairs_hint_after_persistence_with_stable_id_and_floor_point():
    tr = tracker()
    s = [FeatureSighting(t, 'stairs', 0.8, (2.1, 1.0, 0.1), (1.0, 1.0, 0.4),
                         (1.7, 1.0, 0.0)) for t in (0.0, 0.3, 0.6, 1.0, 1.7)]
    hints = feed(tr, s)
    assert [h.stamp for h in hints] == [0.6, 1.7]          # 2 Hz limit
    assert {h.hint_id for h in hints} == {1}
    h = hints[0]
    assert h.near == h.far == (2, 1) and h.position == (1.7, 1.0)


def test_terrain_uses_floor_ray_cell_centre():
    tr = tracker()
    s = [FeatureSighting(t, 'uneven_terrain', 0.7, None, (0.0, 0.0, 0.4),
                         (1.1, 0.1, 0.0)) for t in (0.0, 0.1, 0.2)]
    (h,) = feed(tr, s)
    assert h.near == (1, 0) and h.position == (PITCH, 0.0)


def test_curtain_pairs_from_both_sides_share_an_id():
    tr = tracker()
    from_left = [FeatureSighting(t, 'curtain', 0.9, (0.51, 0.0, 0.3),
                                 (0.0, 0.0, 0.4)) for t in (0.0, 0.1, 0.2)]
    from_right = [FeatureSighting(t, 'curtain', 0.9, (0.51, 0.0, 0.3),
                                  (1.02, 0.0, 0.4)) for t in (5.0, 5.1, 5.2)]
    a = feed(tr, from_left)
    b = feed(tr, from_right)
    assert (a[0].near, a[0].far) == ((0, 0), (1, 0))
    assert (b[0].near, b[0].far) == ((1, 0), (0, 0))
    assert a[0].hint_id == b[0].hint_id
    assert a[0].position == (0.51, 0.0)


def test_weak_curtain_and_unplaced_features_ignored():
    tr = tracker()
    weak = [FeatureSighting(t, 'curtain', 0.5, (0.51, 0, 0), (0, 0, 0))
            for t in (0, 0.1, 0.2)]
    no_floor = [FeatureSighting(t, 'uneven_terrain', 0.9, None, (0, 0, 0))
                for t in (0, 0.1, 0.2)]
    assert feed(tr, weak + no_floor) == [] and tr.count == 0


def test_requests_ids_expiry_cancel_and_single_resend():
    r = Requests(45.0, 2, 1)
    a = r.ask('second_view', (1, 1), 0.0)
    assert a.request_id == 1 and a.priority == 1 and a.expires == 45.0
    assert r.ask('second_view', (1, 1), 10.0) is None          # live
    assert r.expire(46.0) == [a]
    b = r.ask('second_view', (1, 1), 50.0)                     # one resend
    assert b.request_id == 2
    r.expire(100.0)
    assert r.ask('second_view', (1, 1), 101.0) is None         # no more
    c = r.ask('approach', (0, 1), 0.0, point=(0.3, 1.5, 0.2))
    cancel = r.satisfied('approach', (0, 1))
    assert cancel.cancel and cancel.request_id == c.request_id
    assert r.satisfied('approach', (0, 1)) is None


def test_second_view_cells():
    assert second_view_cells([(0, 1), (1, 1), (2, 2)], [(0, 1), (1, 1)],
                             (1, 1)) == [(0, 1)]


def test_rate_ring_window_and_fallback():
    ring = RateRing(5.0)
    for t in range(10):
        ring.put('left', float(t), t)
    assert [i for _, i in ring.around('left', 7.2, 0.5)] == [7]
    assert [i for _, i in ring.around('left', 1.0, 0.5)] == [4]   # oldest
    assert ring.around('front', 1.0, 0.5) == []


def test_choose_frame_lowest_rate_then_sharpest():
    sharp = np.zeros((40, 40), np.uint8)
    sharp[::2] = 255
    blurry = cv2.GaussianBlur(sharp, (0, 0), 3)
    imu = [(0.0, 0.5), (1.0, 0.1), (2.0, 0.1)]
    assert choose_frame([(0.0, sharp), (1.0, blurry)], imu)[0] == 1.0
    assert choose_frame([(1.0, blurry), (2.0, sharp)], imu)[0] == 2.0
    assert choose_frame([], imu) is None


def _grid():
    # 2 m x 2 m at 0.05 m, origin (-1, -1); a wall along x = 0.5.
    w = h = 40
    data = [0] * (w * h)
    for j in range(h):
        data[j * w + 30] = 100
    return OccGrid(0.05, -1.0, -1.0, 0.0, w, h, data)


def test_open_view_check():
    g = _grid()
    assert view_is_open(g, 0.0, 0.0, 0.0, 0.8) is False     # wall ahead
    assert view_is_open(g, 0.0, 0.0, 3.1416, 0.8) is True   # open behind
    assert view_is_open(g, 0.0, 0.0, 0.0, 0.3) is True      # wall too far
    assert view_is_open(g, 5.0, 5.0, 0.0, 0.8) is None      # off the map


def test_first_occupied_distance():
    g = _grid()
    assert abs(first_occupied(g, 0.0, 0.0, 0.0, 0.8) - 0.5) <= 0.025
    assert first_occupied(g, 0.0, 0.0, 3.1416, 0.8) == float('inf')
    assert first_occupied(g, 0.0, 0.0, 0.0, 0.3) == float('inf')
    assert first_occupied(g, 5.0, 5.0, 0.0, 0.8) is None


def test_make_grid_is_compact_and_capped():
    g = make_grid(0.05, -1.0, -1.0, 0.0, 40, 40, bytes(1600), 10000)
    assert g.data.dtype == np.int8 and g.data.nbytes == 1600
    assert view_is_open(g, 0.0, 0.0, 0.0, 0.8) is True
    assert make_grid(0.05, 0.0, 0.0, 0.0, 200, 100, bytes(20000),
                     10000) is None                      # over the cap
    assert make_grid(0.05, 0.0, 0.0, 0.0, 40, 40, bytes(10), 10000) is None


def test_cell_exit_distance():
    from lite3_perception.core.frames import cell_exit_distance
    p = 1.02
    assert math.isclose(cell_exit_distance(0.0, 0.0, 0.0, (0, 0), p), 0.51)
    assert math.isclose(cell_exit_distance(0.2, 0.0, math.pi, (0, 0), p),
                        0.71)
    # Walk A request 4: camera at (0.83, 0.70) in (1, 1), looking -x.
    assert math.isclose(cell_exit_distance(0.83, 0.70, math.pi, (1, 1), p),
                        0.32, abs_tol=1e-9)
    # Diagonal: leaves through the nearer edge.
    d = cell_exit_distance(0.0, 0.0, math.pi / 4, (0, 0), p)
    assert math.isclose(d, 0.51 * math.sqrt(2))
    assert cell_exit_distance(0.6, 0.0, 0.0, (0, 0), p) == 0.0  # outside


def test_blind_view_kinds_share_one_priority_and_are_separate():
    r = Requests(45.0, 2, 1, blind_view_priority=3)
    a = r.ask('blind_view:left', (1, 0), 0.0, 'left lost', (1.0, 0.5, 0.3))
    b = r.ask('blind_view:right', (1, 0), 0.0, 'right lost')
    assert a.priority == b.priority == 3
    assert a.request_id != b.request_id and a.point == (1.0, 0.5, 0.3)
    assert r.ask('blind_view:left', (1, 0), 1.0) is None       # live
    assert r.satisfied('blind_view:left', (1, 0)).cancel
    assert ('blind_view:right', (1, 0)) in r.live


def test_stairs_front_only_and_pushed_away_from_the_camera():
    # Head-on from the cell before, the first step's edge is on the
    # boundary (x = 1.53 between cells 1 and 2) and snaps to the robot's
    # cell; pushed 0.25 m away it lands in the stairs cell. Side cameras
    # are ignored.
    ht = HintTracker(PITCH, 3, 2.0, 10.0, 0.6, 0.15, ('front',), 0.25)
    edge = (1.50, 0.0, 0.1)
    out = [ht.add(FeatureSighting(t, 'stairs', 0.8, edge, (0.7, 0.0, 0.4),
                                  None, 'front'), t)
           for t in (0.0, 0.2, 0.4)]
    assert out[-1] is not None and out[-1].near == (2, 0)
    side = HintTracker(PITCH, 3, 2.0, 10.0, 0.6, 0.15, ('front',), 0.25)
    assert all(side.add(FeatureSighting(t, 'stairs', 0.8, edge,
                                        (1.5, 0.8, 0.4), None, 'left'), t)
               is None for t in (0.0, 0.2, 0.4, 0.6))
    plain = HintTracker(PITCH, 3, 2.0, 10.0, 0.6, 0.15)
    out = [plain.add(FeatureSighting(t, 'stairs', 0.8, edge,
                                     (0.7, 0.0, 0.4), None, 'left'), t)
           for t in (0.0, 0.2, 0.4)]
    assert out[-1].near == (1, 0)          # old behaviour without the rules


def test_terrain_below_min_score_does_not_count():
    """Weak terrain sightings are ignored; strong ones are hinted."""
    t = HintTracker(1.02, 2, 2.0, 2.0, 0.6, 0.15, terrain_min_score=0.55)

    def seen(time, score):
        return t.add(FeatureSighting(time, 'uneven_terrain', score, None,
                                     (0.0, 0.0, 0.5),
                                     floor=(1.02, 0.0, 0.0)), time)

    assert seen(0.0, 0.5) is None and seen(0.1, 0.5) is None
    assert seen(0.2, 0.7) is None
    hint = seen(0.3, 0.7)
    assert hint is not None and hint.near == (1, 0)
