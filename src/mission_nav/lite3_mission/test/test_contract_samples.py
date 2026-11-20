"""
Perception's contract samples through mission control's core logic.

Loads the hint and attention samples in
perception/lite3_perception/samples/contract/ (read only, owned by
perception), converts them as mission_control_node does, and checks that the
conventions in that folder's README hold for core/hints.py and
core/attention.py: stable hint_id (curtain seen from both sides, stairs
refined), one-cell features, request priority and cancels, the QR stand-off
pose. Attention limits come from config/mission_nav.yaml.
"""

import math
import os

from lite3_mission.core.attention import (
    ACCEPT, AttentionParams, AttentionPolicy, CANCEL_ACTIVE, DECLINE, Request)
from lite3_mission.core.hints import (
    Hint, HintStore, KIND_CURTAIN, KIND_STAIRS, valid)
from lite3_mission.core.states import ContractState as S
import pytest
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
SAMPLES = os.path.normpath(os.path.join(
    HERE, '..', '..', '..', 'perception', 'lite3_perception', 'samples',
    'contract'))
CONFIG = os.path.join(HERE, '..', 'config', 'mission_nav.yaml')
PITCH = 1.02

pytestmark = pytest.mark.skipif(
    not os.path.isdir(SAMPLES), reason=f'no contract samples at {SAMPLES}')


def load(rel):
    with open(os.path.join(SAMPLES, rel)) as f:
        return yaml.safe_load(f)


def to_hint(rel, stamp_s):
    m = load(rel)
    return Hint(m['hint_id'], m['kind'],
                (m['near_cell_x'], m['near_cell_y']),
                (m['far_cell_x'], m['far_cell_y']),
                (m['position']['x'], m['position']['y']), m['confidence'],
                stamp_s)


def to_request(rel, expires_s=None):
    m = load(rel)
    exp = m['expires']['sec'] + m['expires']['nanosec'] * 1e-9
    return Request(m['request_id'], m['type'], m['cancel'], m['has_target'],
                   (m['cell_x'], m['cell_y']), m['has_point'],
                   (m['point']['x'], m['point']['y']), m['priority'],
                   exp if expires_s is None else expires_s, m['reason'])


def policy():
    with open(CONFIG) as f:
        cfg = yaml.safe_load(f)
    p = next(v['ros__parameters'] for v in cfg.values()
             if 'detour_max_s' in v.get('ros__parameters', {}))
    return AttentionPolicy(AttentionParams(
        p['detour_max_s'], p['detour_budget_fraction'], p['expected_run_s'],
        p['detour_path_factor'], p['nominal_speed_mps'],
        p['approach_distance_m'], PITCH))


def timeline(topic):
    return [s for s in load('scenario.yaml')['steps'] if s['topic'] == topic]


def test_every_hint_sample_is_valid():
    files = sorted(os.listdir(os.path.join(SAMPLES, 'hints')))
    assert files
    for f in files:
        assert valid(to_hint(os.path.join('hints', f), 0.0)) == '', f


def test_hint_timeline_merges_by_id():
    store = HintStore(1.0)
    results = {}
    for s in timeline('/perception/hints'):
        results.setdefault(s['file'], store.add(to_hint(s['file'],
                                                        float(s['t']))))
    assert results['hints/curtain_from_kitchen.yaml'] == 'new'
    assert results['hints/curtain_from_clinic.yaml'] == 'updated'
    assert results['hints/stairs_first_sighting.yaml'] == 'new'
    assert results['hints/stairs_refined.yaml'] == 'updated'
    assert len(store) == 4
    stairs = store.stairs_candidates()
    assert len(stairs) == 1 and stairs[0].confidence == pytest.approx(0.91)
    assert store.terrain_cells() == [(4, 0), (4, 1)]


def test_curtain_freshness_follows_the_stamp():
    store = HintStore(1.0)
    h = to_hint('hints/curtain_from_kitchen.yaml', 100.0)
    store.add(h)
    assert [c.hint_id for c in store.fresh_curtains(100.5)] == [1]
    assert store.fresh_curtains(103.0) == []
    assert h.kind == KIND_CURTAIN and h.near != h.far


def test_unset_expiry_is_declined():
    d = policy().offer(to_request('attention/second_view_workshop.yaml'),
                       10.0, (PITCH, 0.0), S.EXPLORING)
    assert d.action == DECLINE and d.reason == 'expired'


def test_second_view_accepted_then_cancelled():
    pol = policy()
    now = 20.0
    req = to_request('attention/second_view_workshop.yaml', now + 45.0)
    assert pol.offer(req, now, (PITCH, 0.0), S.EXPLORING).action == ACCEPT
    assert pol.approach_pose(req, (PITCH, 0.0))[:2] == \
        pytest.approx((PITCH, PITCH))
    cancel = to_request('attention/second_view_workshop_cancel.yaml',
                        now + 45.0)
    assert pol.offer(cancel, now + 10.0, (PITCH, PITCH),
                     S.APPROACHING).action == CANCEL_ACTIVE


def test_qr_approach_stands_off_the_wall():
    pol = policy()
    now = 48.0
    robot = (2 * PITCH, 0.0)
    req = to_request('attention/approach_qr_kitchen.yaml', now + 45.0)
    assert req.rank() > to_request(
        'attention/second_view_workshop.yaml', now + 45.0).rank()
    assert pol.offer(req, now, robot, S.EXPLORING).action == ACCEPT
    x, y, yaw = pol.approach_pose(req, robot)
    d = math.hypot(x - 2.1, y - 0.5)
    assert d == pytest.approx(pol.params.approach_distance_m)
    assert y < 0.5                       # inside the kitchen, facing the QR
    assert math.cos(yaw - math.atan2(0.5 - y, 2.1 - x)) == pytest.approx(1.0)


def test_approach_without_point_goes_to_cell_centre():
    pol = policy()
    req = to_request('variants/attention_approach_no_point.yaml', 45.0)
    assert pol.offer(req, 0.0, (2 * PITCH, 0.0), S.EXPLORING).action == ACCEPT
    assert pol.approach_pose(req, (2 * PITCH, 0.0))[:2] == \
        pytest.approx((2 * PITCH, -PITCH))


def test_stairs_sample_is_a_one_cell_feature():
    h = to_hint('hints/stairs_refined.yaml', 0.0)
    assert h.kind == KIND_STAIRS and h.near == h.far == (3, 0)
