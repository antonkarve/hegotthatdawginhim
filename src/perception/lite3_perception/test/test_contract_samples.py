"""Contract sample messages for mission_nav (samples/contract/README.md)."""

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from lite3_interfaces.msg import AttentionRequest, Hint, Report
from lite3_perception.core.cells import cell_centre, load_cell_pitch
from lite3_perception.core.competition import load_competition
import pytest
from rosidl_runtime_py.set_message import set_message_fields
from rosidl_runtime_py.utilities import get_message
import yaml

PKG = Path(__file__).resolve().parent.parent
SAMPLES = PKG / 'samples' / 'contract'
SCENARIO = yaml.safe_load((SAMPLES / 'scenario.yaml').read_text())
STEPS = SCENARIO['steps'] + SCENARIO['variants']
COMPETITION = load_competition(str(PKG / 'config' / 'competition.yaml'))
PITCH = load_cell_pitch(os.path.join(
    get_package_share_directory('lite3_bringup'), 'config', 'arena.yaml'))
CONTRACT_QOS = {
    '/reports': ('reliable', 'transient_local', 20),
    '/perception/alerts': ('reliable', 'transient_local', 20),
    '/perception/hints': ('reliable', 'volatile', 10),
    '/perception/attention': ('reliable', 'transient_local', 20),
}


def _load(step):
    topic = SCENARIO['topics'][step['topic']]
    msg = get_message(topic['type'])()
    data = yaml.safe_load((SAMPLES / step['file']).read_text())
    set_message_fields(msg, data, expand_time_now=True)
    return msg, data


def _ids(step):
    return step['file']


def test_every_file_is_listed_once():
    """Each sample file appears in the scenario exactly once."""
    on_disk = sorted(str(p.relative_to(SAMPLES))
                     for p in SAMPLES.rglob('*.yaml')
                     if p.name != 'scenario.yaml')
    listed = sorted(s['file'] for s in STEPS)
    assert listed == on_disk


def test_topics_match_contract_qos():
    """Topic list and QoS are those of docs/SPEC.md section 7.1."""
    got = {name: (t['qos']['reliability'], t['qos']['durability'],
                  t['qos']['depth'])
           for name, t in SCENARIO['topics'].items()}
    assert got == CONTRACT_QOS


def test_timeline_is_ordered():
    """Timeline steps are in time order."""
    times = [s['t'] for s in SCENARIO['steps']]
    assert times == sorted(times)


@pytest.mark.parametrize('step', STEPS, ids=_ids)
def test_sample_loads_into_its_type(step):
    """Every field of the file exists in the message type."""
    msg, _ = _load(step)
    if hasattr(msg, 'header'):
        assert msg.header.frame_id == 'arena'


@pytest.mark.parametrize('step', [s for s in STEPS
                                  if s['topic'] == '/perception/hints'],
                         ids=_ids)
def test_hint_follows_contract(step):
    """Hint cells and positions follow section 7.2 and spec section 8."""
    msg, data = _load(step)
    assert data['header']['stamp'] == 'now'
    assert 0.0 <= msg.confidence <= 1.0
    near = (msg.near_cell_x, msg.near_cell_y)
    far = (msg.far_cell_x, msg.far_cell_y)
    p = msg.position
    assert p.z == 0.0
    if msg.kind == Hint.KIND_CURTAIN:
        dx, dy = abs(near[0] - far[0]), abs(near[1] - far[1])
        assert sorted((dx, dy)) == [0, 1]
        mid = [(a + b) / 2 * PITCH for a, b in zip(near, far)]
        assert (p.x, p.y) == pytest.approx(mid, abs=0.01)
    elif msg.kind == Hint.KIND_STAIRS:
        assert near == far
        # Floor point: inside the stairs cell or at most a margin outside it.
        cx, cy = cell_centre(*near, PITCH)
        assert abs(p.x - cx) <= PITCH and abs(p.y - cy) <= PITCH
    elif msg.kind == Hint.KIND_UNEVEN_TERRAIN:
        assert near == far
        assert (p.x, p.y) == pytest.approx(cell_centre(*near, PITCH),
                                           abs=0.01)
    else:
        pytest.fail(f'unexpected hint kind {msg.kind}')


def test_hint_ids_are_stable_per_feature():
    """One hint_id per physical feature, one kind per hint_id."""
    features = {}
    for step in STEPS:
        if step['topic'] != '/perception/hints':
            continue
        msg, _ = _load(step)
        cells = frozenset({(msg.near_cell_x, msg.near_cell_y),
                           (msg.far_cell_x, msg.far_cell_y)})
        assert features.setdefault(msg.hint_id, (msg.kind, cells)) == (
            msg.kind, cells)


@pytest.mark.parametrize('step', [s for s in STEPS
                                  if s['topic'] == '/perception/attention'],
                         ids=_ids)
def test_attention_follows_contract(step):
    """Requests carry a target, a priority and an expiry to fill in."""
    msg, _ = _load(step)
    assert msg.type in (AttentionRequest.TYPE_APPROACH,
                        AttentionRequest.TYPE_SECOND_VIEW)
    assert msg.has_target
    expected = 2 if msg.type == AttentionRequest.TYPE_APPROACH else 1
    assert msg.priority == expected
    assert msg.reason
    if not msg.cancel:
        assert step.get('expires_in_s') == 45
    if msg.has_point:
        cx, cy = cell_centre(msg.cell_x, msg.cell_y, PITCH)
        assert abs(msg.point.x - cx) <= PITCH / 2 + 0.01
        assert abs(msg.point.y - cy) <= PITCH / 2 + 0.01


def test_cancels_follow_their_request():
    """A cancel repeats the id and type of a request sent earlier."""
    sent = {}
    for step in SCENARIO['steps']:
        if step['topic'] != '/perception/attention':
            continue
        msg, _ = _load(step)
        if msg.cancel:
            assert sent[msg.request_id] == (msg.type, msg.cell_x, msg.cell_y)
        else:
            assert msg.request_id not in sent
            sent[msg.request_id] = (msg.type, msg.cell_x, msg.cell_y)


@pytest.mark.parametrize('step', [s for s in STEPS
                                  if s['topic'] == '/reports'], ids=_ids)
def test_report_matches_task_and_vocab(step):
    """Reports use competition.yaml tasks and the booklet vocabularies."""
    msg, _ = _load(step)
    tasks = {t.task_id: t for t in COMPETITION.tasks}
    vocab = COMPETITION.vocab
    assert msg.task_type == tasks[msg.task_id].task_type
    assert msg.scene_type in vocab.scene_types + ('',)
    labels = {'object': vocab.object_labels, 'hazard': vocab.hazard_labels}
    assert msg.label in labels.get(msg.task_type, ()) + ('',)
    if msg.task_type == 'qr':
        assert not msg.has_cell
    if msg.has_cell:
        centre = cell_centre(msg.cell_x, msg.cell_y, PITCH)
        assert (msg.position.x, msg.position.y) == pytest.approx(
            centre, abs=0.01)
    if msg.status == Report.STATUS_NONE:
        assert not msg.has_cell and msg.score == 0.0


def test_timeline_reports_every_task():
    """The timeline starts every task at NONE and ends it ACCEPTED."""
    last = {}
    for step in SCENARIO['steps']:
        if step['topic'] == '/reports':
            msg, _ = _load(step)
            last.setdefault(msg.task_id, [])
            last[msg.task_id].append(msg.status)
    assert set(last) == {t.task_id for t in COMPETITION.tasks}
    for statuses in last.values():
        assert statuses[0] == Report.STATUS_NONE
        assert statuses[-1] == Report.STATUS_ACCEPTED
