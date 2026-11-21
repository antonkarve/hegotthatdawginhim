"""P6 R1: task candidates, assignment and submission rules (core/tasks.py)."""

import copy
import os

from lite3_perception.core.cell_map import CellMap, Vote
from lite3_perception.core.competition import parse_competition
from lite3_perception.core.tasks import QrTally, TaskBook
import yaml

CONFIG = os.path.join(os.path.dirname(__file__), '..', 'config',
                      'competition.yaml')
PITCH = 1.02


def comp(fallback='any'):
    with open(CONFIG) as f:
        data = yaml.safe_load(f)
    data = copy.deepcopy(data)
    data['tasks']['M05']['fallback'] = fallback
    return parse_competition(data)


def book(c=None, **kw):
    args = dict(item_min_score=1.0, submit_threshold=1.0,
                overwrite_margin=1.0, finishing_min_score=0.5)
    args.update(kw)
    return TaskBook(c or comp(), **args)


def cmap():
    return CellMap({'course': 1.0, 'cloud': 1.0}, 1.0, 0.5, 1.0, 1.0, 0.4)


_rid = [0]


def vlm(m, cell, scene, objects=(), hazards=(), person=False, n=1,
        weight_backend='course'):
    for _ in range(n):
        _rid[0] += 1
        m.add_vlm(cell, weight_backend, _rid[0],
                  Vote(scene, objects, hazards, person, 0.9))


def ids(subs):
    return {s.task_id: s for s in subs}


def test_object_and_hazard_submitted_with_cell_centre():
    m, q, b = cmap(), QrTally(), book()
    vlm(m, (3, 2), 'clinic', ['medical_kit'])
    vlm(m, (4, 2), 'kitchen', hazards=['high_voltage'])
    subs = ids(b.decide(m, q))
    assert subs['M01'].cell == (3, 2) and subs['M01'].scene_type == 'clinic'
    assert subs['M01'].pos(PITCH) == (3.06, 2.04)
    assert subs['M02'].label == 'high_voltage'
    assert b.decide(m, q) == []                    # nothing new


def test_unresolved_or_none_scene_gives_no_item_candidate():
    m, q, b = cmap(), QrTally(), book()
    vlm(m, (1, 1), 'none', ['medical_kit'])
    strict = CellMap({'course': 1.0, 'cloud': 1.0}, 1.0, 0.5, 2.0, 1.0, 0.4)
    strict.add_vlm((2, 2), 'course', 1, Vote('clinic', ['medical_kit'], [],
                                             False, 0.9))
    strict.add_vlm((2, 2), 'cloud', 1, Vote('kitchen', [], [], False, 0.9))
    assert strict.resolved((2, 2)) is None
    assert 'M01' not in ids(b.decide(m, q))
    assert 'M01' not in ids(book().decide(strict, q))


def test_overwrite_only_on_clear_lead_and_tie_keeps():
    m, q, b = cmap(), QrTally(), book()
    vlm(m, (3, 2), 'clinic', ['medical_kit'])
    assert ids(b.decide(m, q))['M01'].cell == (3, 2)
    vlm(m, (5, 5), 'clinic', ['medical_kit'])
    assert b.decide(m, q) == []                    # 1 vs 1: tie keeps
    vlm(m, (5, 5), 'clinic', ['medical_kit'])
    subs = ids(b.decide(m, q))                     # 2 >= 1 + 1
    assert subs['M01'].cell == (5, 5)
    vlm(m, (3, 2), 'clinic', ['medical_kit'])
    assert b.decide(m, q) == []                    # 2 < 2 + 1
    vlm(m, (3, 2), 'clinic', ['medical_kit'])
    assert ids(b.decide(m, q))['M01'].cell == (3, 2)   # 3 >= 2 + 1


def test_rescened_submission_is_replaced():
    m, q, b = cmap(), QrTally(), book()
    vlm(m, (3, 2), 'clinic', ['medical_kit'])
    assert ids(b.decide(m, q))['M01'].scene_type == 'clinic'
    vlm(m, (3, 2), 'kitchen', n=2)                 # kitchen 2 >= 1 + 1
    assert m.resolved((3, 2)) == 'kitchen'
    subs = ids(b.decide(m, q))
    assert subs['M01'].scene_type == 'kitchen' and subs['M01'].cell == (3, 2)


def test_scene_target_on_object_task():
    c = comp()
    data = yaml.safe_load(open(CONFIG))
    data['tasks']['M01']['scene_type'] = 'clinic'
    b = book(parse_competition(data))
    m, q = cmap(), QrTally()
    vlm(m, (1, 1), 'kitchen', ['medical_kit'], n=3)
    assert 'M01' not in ids(b.decide(m, q))
    vlm(m, (2, 1), 'clinic', ['medical_kit'])
    assert ids(b.decide(m, q))['M01'].cell == (2, 1)
    assert c.tasks[0].task_id == 'M01'


def test_survivors_m03_then_m05_distinct_cells_from_qr():
    m, q, b = cmap(), QrTally(), book()
    vlm(m, (2, 3), 'kitchen', person=True, n=2)    # M03 target kitchen
    vlm(m, (3, 3), 'market', person=True)
    vlm(m, (4, 4), 'kitchen', person=True)
    q.add('My friend is in the market.')
    subs = ids(b.decide(m, q))
    assert subs['M03'].cell == (2, 3)
    assert subs['M05'].cell == (3, 3) and subs['M05'].scene_type == 'market'
    assert subs['M04'].message == 'My friend is in the market.'
    assert subs['M04'].cell is None and subs['M04'].pos(PITCH) is None


def test_from_qr_fallback_any_and_distinct():
    m, q, b = cmap(), QrTally(), book(comp('any'))
    vlm(m, (2, 3), 'kitchen', person=True, n=2)
    subs = ids(b.decide(m, q))
    assert subs['M03'].cell == (2, 3)
    assert 'M05' not in subs                       # only cell is taken
    vlm(m, (0, 1), 'workshop', person=True)
    assert ids(b.decide(m, q))['M05'].cell == (0, 1)


def test_from_qr_fallback_wait():
    m, q, b = cmap(), QrTally(), book(comp('wait'))
    vlm(m, (0, 1), 'workshop', person=True)
    assert 'M05' not in ids(b.decide(m, q))
    q.add('Look in the workshop')
    assert ids(b.decide(m, q))['M05'].cell == (0, 1)


def test_distinct_cells_can_be_turned_off():
    m, q = cmap(), QrTally()
    b = book(comp('any'), survivor_tasks_distinct_cells=False)
    vlm(m, (2, 3), 'kitchen', person=True, n=2)
    subs = ids(b.decide(m, q))
    assert subs['M03'].cell == subs['M05'].cell == (2, 3)


def test_qr_first_wins_ties_and_overwrite_by_decodes():
    m, q, b = cmap(), QrTally(), book()
    q.add('A')
    q.add('B')
    assert ids(b.decide(m, q))['M04'].message == 'A'
    assert b.decide(m, q) == []
    q.add('B')                                     # B 2 >= A 1 + 1
    assert ids(b.decide(m, q))['M04'].message == 'B'
    q.add('A')
    assert b.decide(m, q) == []                    # A 2 < B 2 + 1


def test_finishing_submits_weak_candidates_only_for_open_tasks():
    m = CellMap({'course': 0.5, 'cloud': 1.0}, 1.0, 0.5, 0.5, 1.0, 0.4)
    q, b = QrTally(), book()
    m.add_vlm((3, 2), 'course', 1, Vote('clinic', ['medical_kit'], [],
                                        False, 0.9))
    m.add_vlm((4, 2), 'cloud', 1, Vote('kitchen', [], ['high_voltage'],
                                       False, 0.9))
    first = ids(b.decide(m, q))
    assert 'M01' not in first and 'M02' in first     # 0.5 < item_min
    final = ids(b.decide(m, q, finishing=True))
    assert final['M01'].cell == (3, 2) and 'M02' not in final
    m2 = CellMap({'course': 0.25, 'cloud': 1.0}, 1.0, 0.5, 0.25, 1.0, 0.4)
    m2.add_vlm((3, 2), 'course', 1, Vote('clinic', ['medical_kit'], [],
                                         False, 0.9))
    assert 'M01' not in ids(book().decide(m2, q, finishing=True))


def test_qr_stray_codes_are_never_the_answer():
    # Practice arenas hold stray codes ("J", "I", "27199"): counted, but
    # only texts that read as messages answer the QR task.
    c = comp()
    m, q, b = cmap(), QrTally(c.scene_synonyms, 3), book(c)
    for _ in range(5):
        q.add('J')
    q.add('27199')
    assert q.best() is None
    assert 'M04' not in [s.task_id for s in b.decide(m, q)]
    q.add('My friend is in the market.')
    assert q.best() == ('My friend is in the market.', 1)
    (sub,) = [s for s in b.decide(m, q) if s.task_id == 'M04']
    assert sub.message == 'My friend is in the market.'
    assert q.counts['J'] == 5
