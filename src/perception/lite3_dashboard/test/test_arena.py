"""Stage 2 core: geometry, hint shapes, map image, arena state and cell panel."""

import math

import numpy as np
import pytest

from lite3_dashboard.core import arena as ar
from lite3_dashboard.core.model import TaskRow

P = 1.02


def test_yaw_and_compose():
    assert ar.yaw_from_quat(0, 0, math.sin(0.4), math.cos(0.4)) == pytest.approx(0.8)
    a = (1.0, 2.0, math.pi / 2)
    x, y, t = ar.compose(a, (1.0, 0.0, math.pi / 2))
    assert (x, y) == pytest.approx((1.0, 3.0)) and abs(t) == pytest.approx(math.pi)
    assert ar.apply(a, 0.0, 1.0) == pytest.approx((0.0, 2.0))


def test_cells():
    assert ar.cell_of(0.50, -0.52, P) == (0, -1)
    assert ar.cell_of(2.04, 1.0, P) == (2, 1)
    assert ar.cell_centre((2, -1), P) == pytest.approx((2.04, -1.02))
    assert ar.side_segment((2, 0), (2, -1), P) == pytest.approx((1.53, -0.51, 2.55, -0.51))
    assert ar.side_segment((1, 0), (2, 0), P) == pytest.approx((1.53, -0.51, 1.53, 0.51))
    assert ar.side_segment((1, 0), (2, 1), P) is None


def test_load_pitch(tmp_path):
    f = tmp_path / 'arena.yaml'
    f.write_text('cell_pitch_m: 1.0\n')
    assert ar.load_pitch(str(f)) == 1.0
    assert ar.load_pitch(str(tmp_path / 'missing.yaml'), 1.02) == 1.02
    assert ar.load_pitch('', 1.02) == 1.02


def test_grid_to_gray():
    img = ar.grid_to_gray([-1, 0, 100, 50, 0, 0], 3, 2)
    assert img.shape == (2, 3) and img.dtype == np.uint8
    assert img[0, 0] == 200 and img[0, 1] == 255 and img[0, 2] == 0
    assert 120 < img[1, 0] < 135


def _hint(kind, near, far, pos=(0.0, 0.0), hid=1, t=100.0):
    return ar.HintInfo(hint_id=hid, kind=kind, near=near, far=far, position=pos,
                       confidence=0.8, received_at=t)


def test_hint_shapes():
    assert ar.hint_shape(_hint(1, (2, 0), (2, -1)), P)[0] == 'edge'
    assert ar.hint_shape(_hint(2, (3, 0), (3, 0)), P) == pytest.approx(('cell', 3.06, 0.0))
    tape = ar.hint_shape(_hint(5, (4, 0), (5, 0), pos=(4.4, 0.1)), P)
    assert tape[0] == 'tape' and tape[1:3] == (4.4, 0.1)
    # Drawn across the opening (along y), centred on the measured midpoint.
    assert tape[3] == pytest.approx(4.4) and tape[4] == pytest.approx(0.1 - 0.51)
    # A malformed curtain (not neighbours) falls back to a point.
    assert ar.hint_shape(_hint(1, (0, 0), (2, 2), pos=(1, 1)), P)[0] == 'point'


def test_attention_expiry():
    assert ar.attention_expiry(1000.0, 50.0, 95.0) == 1045.0
    assert ar.attention_expiry(1000.0, 50.0, 0.0, 60.0) == 1060.0


def test_state_hints_attention_lists():
    s = ar.ArenaState(P)
    s.on_hint(_hint(2, (3, 0), (3, 0), hid=7, t=10.0))
    s.on_hint(_hint(2, (3, 0), (3, 0), hid=7, t=12.0))
    snap = s.snapshot()
    assert len(snap.hints) == 1 and snap.hints[0].count == 2
    assert snap.hints[0].first_at == 10.0 and snap.hints[0].received_at == 12.0
    a = ar.AttentionInfo(4, 1, 5, (2, 0), (2.1, 0.5), 'qr', 10.0, 40.0)
    s.on_attention(a, cancel=False)
    assert len(s.snapshot().attention) == 1
    s.on_attention(a, cancel=True)
    assert s.snapshot().attention == []
    s.on_attention(a, cancel=False)
    s.expire(39.0)
    assert len(s.snapshot().attention) == 1
    s.expire(41.0)
    assert s.snapshot().attention == []
    s.set_stairs_cells([3, 0])
    s.set_terrain_cells([4, 0, 4, 1])
    s.set_curtain_sides([2, 0, 2, -1])
    s.set_final_boundary([5.0, 0.0, 6.0, 0.0, 5.4, 0.02])
    snap = s.snapshot()
    assert snap.stairs_cells == [(3, 0)] and snap.terrain_cells == [(4, 0), (4, 1)]
    assert snap.curtain_sides == [((2, 0), (2, -1))]
    assert snap.final_boundary == ((5, 0), (6, 0), 5.4, 0.02)
    s.set_final_boundary([])
    assert s.snapshot().final_boundary is None


def test_trail_min_step():
    s = ar.ArenaState(P, trail_max=3, trail_min_step_m=0.1)
    for x in (0.0, 0.05, 0.2, 0.4, 0.6):
        s.set_robot((x, 0.0, 0.0), x)
    snap = s.snapshot()
    assert snap.trail == [(0.2, 0.0), (0.4, 0.0), (0.6, 0.0)]
    assert snap.robot == (0.6, 0.0, 0.0)


def _m(ns, mid, mtype=ar.M_TEXT, x=0.0, y=0.0, text=''):
    return ar.Marker2D('arena', ns, mid, mtype, (x, y, 0.0), (0.1, 0.1), (1, 1, 1, 1),
                       text=text)


def test_markers_and_cell_texts():
    s = ar.ArenaState(P)
    s.on_markers([_m('', 0), _m('cells', 0, ar.M_CUBE_LIST), _m('final', 2)],
                 [ar.A_DELETEALL, ar.A_ADD, ar.A_ADD])
    assert len(s.snapshot().markers) == 2
    s.on_markers([_m('final', 2)], [ar.A_DELETE])
    assert [m.ns for m in s.snapshot().markers] == ['cells']
    s.on_markers([_m('', 0), _m('cells', 0, x=2.04, y=-1.02, text='clinic [hand_tools]')],
                 [ar.A_DELETEALL, ar.A_ADD], cell_texts=True)
    assert s.snapshot().cell_texts == {(2, -1): 'clinic [hand_tools]'}
    # Cell texts do not touch the drawn markers.
    assert len(s.snapshot().markers) == 1
    s.on_markers([_m('', 0)], [ar.A_DELETEALL], cell_texts=True)
    assert s.snapshot().cell_texts == {}
    s.set_path('map', [(0, 0), (1, 0)])
    s.set_map('map', 2, 1, 0.05, (0.0, 0.0, 0.0), [0, 100])
    assert s.frames_wanted() == ['arena', 'map']


def test_cell_detail():
    s = ar.ArenaState(P)
    s.on_markers([_m('cells', 0, x=2.04, y=-1.02, text='clinic [hand_tools]')],
                 [ar.A_ADD], cell_texts=True)
    s.set_curtain_sides([2, 0, 2, -1])
    s.on_hint(_hint(1, (2, 0), (2, -1), hid=1, t=90.0))
    s.on_attention(ar.AttentionInfo(3, 2, 1, (2, -1), None, 'unresolved', 90.0, 130.0),
                   cancel=False)
    s.on_scene_result((2, -1), {'backend': 'course', 'success': True,
                                'scene_type': 'clinic', 'objects': ['hand_tools'],
                                'hazards': [], 'person': True, 'qr': False,
                                'confidence': 0.8, 'latency_s': 3.2})
    s.on_scene_result((2, -1), {'backend': 'cloud', 'success': False, 'error': 'timeout'})
    s.on_located((2, -1), {'camera': 'left', 'class_name': 'person_print',
                           'score': 0.71, 'range_m': 1.3, 'valid': False,
                           'reason': 'top too high'})
    task = TaskRow('M01', 'object', 'clinic', 'hand_tools', cell=(2, -1), status=2,
                   score=1.0)
    text = '\n'.join(s.cell_detail((2, -1), [task], now=100.0))
    for want in ('Cell (2, -1)', 'clinic [hand_tools]', 'curtain side',
                 'Task M01', 'ACCEPTED', 'Hint 1: curtain', '10 s ago',
                 'Attention 3: SECOND_VIEW', 'expires in 30 s',
                 'course: clinic', 'cloud: FAILED timeout',
                 'left person_print 0.71', 'REJECTED top too high'):
        assert want in text, want
    # The newest result is listed first.
    assert text.index('cloud: FAILED') < text.index('course: clinic')
    empty = s.cell_detail((9, 9), [], now=100.0)
    assert empty[1].endswith('-')


def test_new_arena_frame_clears_the_last_run():
    """A restarted stack's new arena frame drops the old run's drawing (run6)."""
    s = ar.ArenaState(1.02)
    assert not s.on_arena_frame((1.0, 2.0, 0.3))           # first: nothing to clear
    s.set_map('map', 10, 10, 0.05, (0.0, 0.0, 0.0), [0] * 100)
    s.set_frame('map', (0.0, 0.0, 0.0))
    s.set_robot((1.0, 0.0, 0.0), 10.0)
    s.set_robot((2.0, 0.0, 0.0), 11.0)
    s.on_hint(_hint(2, (3, 0), (3, 0)))
    s.set_terrain_cells([4, 0])
    assert not s.on_arena_frame((1.03, 2.0, 0.31))         # same frame, noise
    assert len(s.snapshot().trail) == 2
    assert s.on_arena_frame((4.0, -1.0, 1.2))              # brought up elsewhere
    snap = s.snapshot()
    assert snap.trail == [] and snap.robot is None and snap.map is None
    assert not snap.hints and not snap.terrain_cells
    s.set_robot((0.5, 0.0, 0.0), 12.0)                     # the new run draws again
    assert s.snapshot().trail == [(0.5, 0.0)]


def test_clear_run_clears_in_the_same_frame():
    """The operator's reset clears even when the arena frame did not move."""
    s = ar.ArenaState(1.02)
    s.on_arena_frame((1.0, 2.0, 0.3))
    s.set_robot((1.0, 0.0, 0.0), 10.0)
    s.on_hint(_hint(2, (3, 0), (3, 0)))
    s.clear_run()
    snap = s.snapshot()
    assert snap.trail == [] and snap.robot is None and not snap.hints
    assert not s.on_arena_frame((1.0, 2.0, 0.3))           # frame kept: no second clear
