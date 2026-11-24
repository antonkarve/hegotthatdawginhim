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


def comp():
    with open(CONFIG) as f:
        return parse_competition(copy.deepcopy(yaml.safe_load(f)))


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
    vlm(m, (3, 2), 'workshop', ['hand_tools'])
    vlm(m, (4, 2), 'kitchen', hazards=['high_voltage'])
    subs = ids(b.decide(m, q))
    assert subs['M01'].cell == (3, 2) and subs['M01'].scene_type == 'workshop'
    assert subs['M01'].pos(PITCH) == (3.06, 2.04)
    assert subs['M02'].label == 'high_voltage'
    assert b.decide(m, q) == []                    # nothing new


def test_unresolved_or_none_scene_gives_no_item_candidate():
    m, q, b = cmap(), QrTally(), book()
    vlm(m, (1, 1), 'none', ['hand_tools'])
    strict = CellMap({'course': 1.0, 'cloud': 1.0}, 1.0, 0.5, 2.0, 1.0, 0.4)
    strict.add_vlm((2, 2), 'course', 1, Vote('workshop', ['hand_tools'], [],
                                             False, 0.9))
    strict.add_vlm((2, 2), 'cloud', 1, Vote('kitchen', [], [], False, 0.9))
    assert strict.resolved((2, 2)) is None
    assert 'M01' not in ids(b.decide(m, q))
    assert 'M01' not in ids(book().decide(strict, q))


def test_overwrite_only_on_clear_lead_and_tie_keeps():
    m, q, b = cmap(), QrTally(), book()
    vlm(m, (3, 2), 'workshop', ['hand_tools'])
    assert ids(b.decide(m, q))['M01'].cell == (3, 2)
    vlm(m, (5, 5), 'workshop', ['hand_tools'])
    assert b.decide(m, q) == []                    # 1 vs 1: tie keeps
    vlm(m, (5, 5), 'workshop', ['hand_tools'])
    subs = ids(b.decide(m, q))                     # 2 >= 1 + 1
    assert subs['M01'].cell == (5, 5)
    vlm(m, (3, 2), 'workshop', ['hand_tools'])
    assert b.decide(m, q) == []                    # 2 < 2 + 1
    vlm(m, (3, 2), 'workshop', ['hand_tools'])
    assert ids(b.decide(m, q))['M01'].cell == (3, 2)   # 3 >= 2 + 1


def test_rescened_submission_is_replaced():
    m, q, b = cmap(), QrTally(), book()
    vlm(m, (3, 2), 'workshop', ['hand_tools'])
    assert ids(b.decide(m, q))['M01'].scene_type == 'workshop'
    vlm(m, (3, 2), 'kitchen', n=2)                 # kitchen 2 >= 1 + 1
    assert m.resolved((3, 2)) == 'kitchen'
    subs = ids(b.decide(m, q))
    assert subs['M01'].scene_type == 'kitchen' and subs['M01'].cell == (3, 2)


def test_scene_target_on_object_task():
    c = comp()
    data = yaml.safe_load(open(CONFIG))
    data['tasks']['M01']['scene_type'] = 'workshop'
    b = book(parse_competition(data))
    m, q = cmap(), QrTally()
    vlm(m, (1, 1), 'kitchen', ['hand_tools'], n=3)
    assert 'M01' not in ids(b.decide(m, q))
    vlm(m, (2, 1), 'workshop', ['hand_tools'])
    assert ids(b.decide(m, q))['M01'].cell == (2, 1)
    assert c.tasks[0].task_id == 'M01'


def test_finishing_submits_weak_candidates_only_for_open_tasks():
    m = CellMap({'course': 0.5, 'cloud': 1.0}, 1.0, 0.5, 0.5, 1.0, 0.4)
    q, b = QrTally(), book()
    m.add_vlm((3, 2), 'course', 1, Vote('workshop', ['hand_tools'], [],
                                        False, 0.9))
    m.add_vlm((4, 2), 'cloud', 1, Vote('kitchen', [], ['high_voltage'],
                                       False, 0.9))
    first = ids(b.decide(m, q))
    assert 'M01' not in first and 'M02' in first     # 0.5 < item_min
    final = ids(b.decide(m, q, finishing=True))
    assert final['M01'].cell == (3, 2) and 'M02' not in final
    m2 = CellMap({'course': 0.25, 'cloud': 1.0}, 1.0, 0.5, 0.25, 1.0, 0.4)
    m2.add_vlm((3, 2), 'course', 1, Vote('workshop', ['hand_tools'], [],
                                         False, 0.9))
    assert 'M01' not in ids(book().decide(m2, q, finishing=True))


def two_query_map():
    return CellMap({'course': 1.0, 'cloud': 1.0}, 1.0, 0.5, 1.0, 1.0, 0.4, 2)


def test_provisional_submitted_early_and_confirmed_replaces_it_at_once():
    m, q, b = two_query_map(), QrTally(), book(provisional=True)
    vlm(m, (1, 1), 'workshop', ['hand_tools'])         # one query: leak?
    sub = ids(b.decide(m, q))['M01']
    assert sub.cell == (1, 1) and not sub.confirmed
    vlm(m, (0, 1), 'workshop', ['hand_tools'], n=2)     # two queries agree
    sub = ids(b.decide(m, q))['M01']                  # 2 < 1 + 1, but confirmed
    assert sub.cell == (0, 1) and sub.confirmed
    vlm(m, (1, 1), 'workshop', ['hand_tools'], n=3)     # provisional no more
    assert m.resolved((1, 1)) == 'workshop'
    assert ids(b.decide(m, q))['M01'].cell == (1, 1)  # 4 >= 2 + 1


def test_provisional_replaces_confirmed_only_by_the_margin():
    m, q, b = two_query_map(), QrTally(), book(provisional=True)
    vlm(m, (0, 1), 'workshop', ['hand_tools'])
    vlm(m, (0, 1), 'workshop')                        # confirmed, tools 1
    assert ids(b.decide(m, q))['M01'].confirmed
    m.add_vlm((1, 1), 'course', 900, Vote('workshop', ['hand_tools'], [],
                                          False, 0.9))
    assert b.decide(m, q) == []                       # 1 < 1 + 1
    m.add_vlm((1, 1), 'cloud', 900, Vote('workshop', ['hand_tools'], [],
                                         False, 0.9))
    assert m.resolved((1, 1)) is None                 # still one query
    sub = ids(b.decide(m, q))['M01']                  # 2 >= 1 + 1
    assert sub.cell == (1, 1) and not sub.confirmed
    assert b.decide(m, q) == []                       # no flip back


def test_confirmed_leak_replaced_by_better_supported_provisional():
    # Walk A, full bag: two queries from (1, 1) both saw the market over the
    # low wall; the survivor votes are in (0, 1), seen by one query.
    m, q, b = two_query_map(), QrTally(), book(provisional=True)
    vlm(m, (1, 1), 'market', person=True, n=2)
    assert ids(b.decide(m, q))['M05'].cell == (1, 1)
    vlm(m, (0, 1), 'market', person=True)
    for i in range(3):
        m.add_local_survivor((0, 1), i, (0.0, 1.0))
    assert m.survivor_score((0, 1)) == 4 and m.survivor_score((1, 1)) == 2
    sub = ids(b.decide(m, q))['M05']
    assert sub.cell == (0, 1) and not sub.confirmed


def test_provisional_submission_upgraded_in_place_when_confirmed():
    m, q, b = two_query_map(), QrTally(), book(provisional=True)
    vlm(m, (2, 0), 'kitchen', person=True)
    assert not ids(b.decide(m, q))['M05'].confirmed
    vlm(m, (2, 0), 'kitchen')                          # second query
    assert b.decide(m, q) == []                        # same answer: no resend
    assert b.submitted['M05'].confirmed


def test_provisional_off_waits_for_finishing():
    m, q, b = two_query_map(), QrTally(), book()
    vlm(m, (1, 1), 'workshop', ['hand_tools'])
    assert b.decide(m, q) == []
    assert ids(b.decide(m, q, finishing=True))['M01'].cell == (1, 1)
    vlm(m, (0, 1), 'workshop', ['hand_tools'], n=2)
    assert ids(b.decide(m, q, finishing=True))['M01'].cell == (0, 1)


# Booklet v6.4 missions (R1, changed 2026-11-24) ----------------------------

MSG = 'Please help me.'


def decode(q, text, cell, point, n=1):
    """Count n decodes of text, each placed at point in cell."""
    for _ in range(n):
        q.add(text)
        q.place(text, cell, point)


def test_hazard_any_submits_the_label_found():
    m, q, b = cmap(), QrTally(), book()
    vlm(m, (1, 0), 'kitchen', hazards=['chemical'])
    assert ids(b.decide(m, q))['M02'].label == 'chemical'
    vlm(m, (2, 2), 'clinic', hazards=['radioactive'], n=3)
    sub = ids(b.decide(m, q))['M02']               # 3 >= 1 + 1
    assert (sub.label, sub.cell, sub.scene_type) == (
        'radioactive', (2, 2), 'clinic')


def test_m03_is_the_survivor_in_the_qr_cell_and_m05_the_other():
    m, q, b = cmap(), QrTally(), book()
    vlm(m, (2, 3), 'kitchen', person=True)
    vlm(m, (3, 3), 'market', person=True, n=3)     # stronger, no code
    decode(q, MSG, (2, 3), (2.20, 3.50))           # on the wall of (2, 3)
    subs = ids(b.decide(m, q))
    assert subs['M03'].cell == (2, 3) and subs['M03'].scene_type == 'kitchen'
    assert subs['M05'].cell == (3, 3) and subs['M05'].scene_type == 'market'
    assert subs['M04'].message == MSG
    assert subs['M04'].cell is None and subs['M04'].pos(PITCH) is None


def test_code_pushed_out_of_its_cell_links_within_the_band():
    # Code on a side wall of (1, 0) near its doorway, read from (0, 0): the
    # margin rule put it in (0, 0), 0.1 m from the (0, 0)-(1, 0) boundary.
    m, q, b = cmap(), QrTally(), book()
    vlm(m, (1, 0), 'clinic', person=True)
    vlm(m, (0, 0), 'none')
    decode(q, MSG, (0, 0), (0.41, 0.48), n=2)
    subs = ids(b.decide(m, q))
    assert subs['M03'].cell == (1, 0)
    assert subs['M04'].message == MSG


def test_code_outside_the_band_does_not_link():
    m, q, b = cmap(), QrTally(), book()
    vlm(m, (1, 0), 'clinic', person=True)
    decode(q, MSG, (0, 0), (0.20, 0.48), n=2)      # 0.31 m from the boundary
    subs = ids(b.decide(m, q))
    assert 'M03' not in subs and 'M04' not in subs
    assert subs['M05'].cell == (1, 0)


def test_before_a_link_m03_waits_and_m05_moves_when_the_link_comes():
    m, q, b = cmap(), QrTally(), book()
    vlm(m, (2, 3), 'kitchen', person=True, n=2)
    subs = ids(b.decide(m, q))
    assert 'M03' not in subs and 'M04' not in subs
    assert subs['M05'].cell == (2, 3)
    vlm(m, (4, 1), 'workshop', person=True)
    decode(q, MSG, (2, 3), (2.30, 3.55))           # (2, 3) is the M03 cell
    subs = ids(b.decide(m, q))
    assert subs['M03'].cell == (2, 3)
    assert subs['M05'].cell == (4, 1)              # moved off the linked cell


def test_finishing_without_a_link_submits_both_survivors_apart():
    m, q, b = cmap(), QrTally(), book()
    vlm(m, (2, 3), 'kitchen', person=True, n=3)
    vlm(m, (4, 1), 'workshop', person=True)
    assert 'M03' not in ids(b.decide(m, q))
    assert b.submitted['M05'].cell == (2, 3)       # strongest to M05
    final = ids(b.decide(m, q, finishing=True))
    assert final['M03'].cell == (4, 1) and 'M05' not in final
    assert b.submitted['M05'].cell == (2, 3)


def test_finishing_without_a_link_uses_code_evidence():
    m, q, b = cmap(), QrTally(), book()
    vlm(m, (2, 3), 'kitchen', person=True, n=3)
    vlm(m, (4, 1), 'workshop', person=True)
    q.add_code((2, 3))                             # a qr_code box, no text
    final = ids(b.decide(m, q, finishing=True))
    assert final['M03'].cell == (2, 3) and final['M05'].cell == (4, 1)
    m2, q2 = cmap(), QrTally()
    vlm(m2, (2, 3), 'kitchen', person=True, n=3)
    m2.add_vlm((4, 1), 'course', 999, Vote('workshop', [], [], True, 0.9,
                                           qr_visible=True))
    final = ids(book().decide(m2, q2, finishing=True))
    assert final['M03'].cell == (4, 1) and final['M05'].cell == (2, 3)


def test_distinct_cells_can_be_turned_off():
    m, q = cmap(), QrTally()
    b = book(survivor_tasks_distinct_cells=False)
    vlm(m, (2, 3), 'kitchen', person=True, n=2)
    q.add_code((2, 3))
    final = ids(b.decide(m, q, finishing=True))
    assert final['M03'].cell == final['M05'].cell == (2, 3)


def test_unlinked_text_only_when_finishing_and_strays_never():
    m, q = cmap(), QrTally(['J', 'I', '27199'])
    b = book()
    vlm(m, (2, 3), 'kitchen', person=True)
    for _ in range(5):
        decode(q, 'J', (2, 3), (2.2, 3.5))         # stray, even in place
    q.add('27199')
    q.add('Help!')                                 # short, unplaced
    assert 'M04' not in ids(b.decide(m, q))
    assert ids(b.decide(m, q, finishing=True))['M04'].message == 'Help!'
    assert q.counts['J'] == 5


def test_qr_first_wins_ties_and_overwrite_by_decodes():
    m, q, b = cmap(), QrTally(), book()
    vlm(m, (2, 3), 'kitchen', person=True)
    decode(q, 'A', (2, 3), (2.2, 3.5))
    decode(q, 'B', (2, 3), (2.2, 3.5))
    assert ids(b.decide(m, q))['M04'].message == 'A'
    assert b.decide(m, q) == []
    decode(q, 'B', (2, 3), (2.2, 3.5))             # B 2 >= A 1 + 1
    assert ids(b.decide(m, q))['M04'].message == 'B'
    decode(q, 'A', (2, 3), (2.2, 3.5))
    assert b.decide(m, q) == []                    # A 2 < B 2 + 1


def test_m04_message_exactly_as_decoded():
    m, q, b = cmap(), QrTally(), book()
    vlm(m, (2, 3), 'kitchen', person=True)
    text = '  please HELP me.\n'
    decode(q, text, (2, 3), (2.2, 3.5))
    assert ids(b.decide(m, q))['M04'].message == text


def test_survivor_votes_leaking_into_a_corridor_do_not_take_the_link():
    # Walk B, 2026-11-24 replay: the code on the +y wall of the workshop
    # (0, 1) at x 0.39, seen from (1, 1), is pushed into (1, 1) by the
    # margin bias; (1, 1) has leaked survivor votes but no scene.
    m, q, b = cmap(), QrTally(), book()
    vlm(m, (0, 1), 'workshop', person=True)
    vlm(m, (3, 2), 'kitchen', person=True)
    m.add_local_survivor((1, 1), 1, (1.0, 1.0))    # leak, no scene
    decode(q, MSG, (0, 1), (0.32, 1.45))
    decode(q, MSG, (1, 1), (0.39, 1.46), n=3)
    subs = ids(b.decide(m, q))
    assert subs['M03'].cell == (0, 1)
    assert subs['M05'].cell == (3, 2)
