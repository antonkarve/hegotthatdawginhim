"""P6 R1: votes and scene resolution (core/cell_map.py)."""

from lite3_perception.core.cell_map import CellMap, Vote


def cmap(**kw):
    args = dict(weights={'course': 1.0, 'cloud': 1.0}, w_local_survivor=1.0,
                vlm_min_conf=0.5, scene_min_score=1.0, overwrite_margin=1.0,
                min_viewpoint_change_m=0.4)
    args.update(kw)
    return CellMap(**args)


def vote(scene, objects=(), hazards=(), person=False, conf=0.9):
    return Vote(scene, objects, hazards, person, conf)


def test_votes_count_once_per_backend_per_request():
    m = cmap()
    assert m.add_vlm((1, 0), 'course', 1,
                     vote('kitchen', ['food'], person=True))
    assert not m.add_vlm((1, 0), 'course', 1, vote('kitchen', ['food']))
    assert m.add_vlm((1, 0), 'cloud', 1,
                     vote('kitchen', ['food'], ['flammable']))
    assert m.item_score((1, 0), 'food') == 2.0
    assert m.item_score((1, 0), 'flammable') == 1.0
    assert m.survivor_score((1, 0)) == 1.0
    assert m.resolved((1, 0)) == 'kitchen'


def test_low_confidence_and_unknown_backend_ignored():
    m = cmap()
    assert not m.add_vlm((0, 0), 'course', 1, vote('kitchen', conf=0.4))
    assert not m.add_vlm((0, 0), 'other', 1, vote('kitchen'))
    assert m.resolved((0, 0)) is None


def test_one_vote_resolves_at_default_minimum():
    m = cmap()
    m.add_vlm((0, 1), 'course', 1, vote('market'))
    assert m.resolved((0, 1)) == 'market'


def test_resolution_needs_minimum_and_lead():
    m = cmap(scene_min_score=2.0)
    m.add_vlm((0, 1), 'course', 1, vote('market'))
    m.add_vlm((0, 1), 'cloud', 1, vote('kitchen'))
    assert m.resolved((0, 1)) is None              # 1 : 1, below minimum
    m.add_vlm((0, 1), 'course', 2, vote('market'))
    assert m.resolved((0, 1)) == 'market'          # 2 : 1


def test_overwrite_needs_margin():
    m = cmap()
    m.add_vlm((0, 1), 'course', 1, vote('market'))
    assert m.resolved((0, 1)) == 'market'          # 1 >= scene_min
    m.add_vlm((0, 1), 'course', 2, vote('kitchen'))
    assert m.resolved((0, 1)) == 'market'          # tie keeps
    m.add_vlm((0, 1), 'cloud', 2, vote('kitchen'))
    assert m.resolved((0, 1)) == 'kitchen'         # 2 >= 1 + 1


def test_none_is_a_scene_but_not_a_scene_cell():
    m = cmap()
    m.add_vlm((2, 2), 'course', 1, vote('none'))
    m.add_vlm((0, 1), 'course', 1, vote('clinic'))
    assert m.resolved((2, 2)) == 'none'
    assert m.scene_cells() == [(0, 1)]


def test_local_survivor_once_per_pass_or_viewpoint():
    m = cmap()
    assert m.add_local_survivor((1, 1), 1, (1.0, 1.0))
    assert not m.add_local_survivor((1, 1), 1, (1.2, 1.1))
    assert m.add_local_survivor((1, 1), 1, (1.0, 1.5))   # moved 0.5 m
    assert m.add_local_survivor((1, 1), 2, (1.0, 1.0))   # new pass
    assert m.survivor_score((1, 1)) == 3.0
    assert m.has_item_votes((1, 1)) and not m.has_item_votes((5, 5))


def test_weights_per_backend():
    m = cmap(weights={'course': 0.5, 'cloud': 1.0})
    m.add_vlm((0, 0), 'course', 1, vote('clinic', ['medical_kit']))
    assert m.resolved((0, 0)) is None              # 0.5 < scene_min
    assert m.item_score((0, 0), 'medical_kit') == 0.5


def test_scene_needs_two_queries_both_backends_count_once():
    m = cmap(scene_min_requests=2)
    # Both backends answer the same mosaic: one query, not resolved.
    m.add_vlm((1, 1), 'course', 1, vote('market'))
    m.add_vlm((1, 1), 'cloud', 1, vote('market'))
    assert m.resolved((1, 1)) is None
    assert m.leading((1, 1)) == 'market'
    assert m.scene_cells() == [] and m.scene_cells(finishing=True) == [(1, 1)]
    # A second query that disagrees: still unresolved, nothing leads.
    m.add_vlm((1, 1), 'cloud', 2, vote('none'))
    assert m.resolved((1, 1)) is None
    # A third query agreeing with the first resolves it.
    m.add_vlm((1, 1), 'cloud', 3, vote('market'))
    assert m.resolved((1, 1)) == 'market'


def test_finishing_submits_a_one_query_scene():
    import os
    from lite3_perception.core.competition import load_competition
    from lite3_perception.core.tasks import QrTally, TaskBook
    here = os.path.dirname(__file__)
    comp = load_competition(os.path.join(here, '..', 'config',
                                         'competition.yaml'))
    m = cmap(scene_min_requests=2)
    m.add_vlm((0, 1), 'cloud', 1, vote('market', person=True))
    m.add_vlm((0, 1), 'course', 1, vote('market', person=True))
    book = TaskBook(comp, 1.0, 1.0, 1.0, 0.5)
    q = QrTally()
    assert book.decide(m, q) == []
    subs = book.decide(m, q, finishing=True)
    assert any(s.cell == (0, 1) and s.scene_type == 'market' for s in subs)


def _boxes(**changes):
    kw = dict(scene_source='boxes', w_box=0.5, box_min_frames=2,
              box_confirm_frames=3)
    kw.update(changes)
    return CellMap({'course': 1.0, 'cloud': 1.0}, 1.0, 0.5, 1.0, 1.0, 0.4,
                   2, **kw)


def test_boxes_assign_each_scene_to_one_cell_and_confirm_later():
    m = _boxes()
    for i in range(2):
        m.add_box((3, 1), ('front', i), 'kitchen', [], (0.0, 0.0))
    assert m.leading((3, 1)) == 'kitchen' and m.resolved((3, 1)) is None
    for i in range(3):
        m.add_box((3, 2), ('left', i), 'kitchen', [], (1.0, 0.0))
    # The true cell overtakes: the neighbour loses the scene.
    assert m.leading((3, 1)) is None
    assert m.resolved((3, 2)) == 'kitchen'
    assert m.scene_cells() == [(3, 2)]


def test_boxes_count_once_per_frame_and_add_items():
    m = _boxes()
    for _ in range(3):
        m.add_box((0, 2), ('front', 1.0), 'clinic', ['medical_kit'],
                  (0.0, 0.0))
    assert m.boxes[(0, 2)].scenes['clinic'] == 1
    assert m.item_score((0, 2), 'medical_kit') == 0.5
    m.add_box((0, 2), ('front', 2.0), 'clinic', ['survivor'], (0.0, 0.0))
    assert m.survivor_score((0, 2)) == 0.5
    assert m.leading((0, 2)) == 'clinic'


def test_boxes_ignore_cell_query_scenes():
    m = _boxes()
    m.add_vlm((1, 1), 'cloud', 1, Vote('workshop', ['hand_tools'], [],
                                       False, 0.9))
    m.add_vlm((1, 1), 'cloud', 2, Vote('workshop', [], [], False, 0.9))
    assert m.resolved((1, 1)) is None and m.leading((1, 1)) is None
    assert m.item_score((1, 1), 'hand_tools') == 1.0


def test_cells_mode_keeps_box_scenes_out():
    m = CellMap({'cloud': 1.0}, 1.0, 0.5, 1.0, 1.0, 0.4, 1, w_box=0.5)
    for i in range(5):
        m.add_box((2, 2), ('front', i), 'market', ['food'], (0.0, 0.0))
    assert m.resolved((2, 2)) is None and m.assignment() == {}
    assert m.item_score((2, 2), 'food') == 2.5


def test_scene_known_from_a_box_scene_before_confirmation():
    """10.7: a leading box scene is enough to stop asking for views."""
    m = _boxes()
    assert m.scene_known((3, 1)) is None
    m.add_box((3, 1), ('front', 0), 'clinic', [], (0.0, 0.0))
    assert m.scene_known((3, 1)) is None             # below box_min_frames
    m.add_box((3, 1), ('front', 1), 'clinic', [], (0.0, 0.0))
    assert m.resolved((3, 1)) is None
    assert m.scene_known((3, 1)) == 'clinic'


def test_scene_known_from_one_query_naming_a_scene():
    """Box mode ignores query scenes for resolution, not for scene_known."""
    m = _boxes()
    m.add_vlm((1, 1), 'cloud', 1, vote('none'))
    assert m.scene_known((1, 1)) is None             # 'none' names nothing
    assert not m.add_vlm((1, 1), 'cloud', 2, vote('clinic', conf=0.3))
    assert m.scene_known((1, 1)) is None             # below vlm_min_conf
    m.add_vlm((1, 1), 'cloud', 3, vote('clinic'))
    assert m.leading((1, 1)) is None
    assert m.scene_known((1, 1)) == 'clinic'


def test_scene_known_is_the_resolved_scene_in_cells_mode():
    m = cmap(scene_min_requests=2)
    m.add_vlm((0, 1), 'course', 1, vote('market'))
    assert m.resolved((0, 1)) is None
    assert m.scene_known((0, 1)) == 'market'
    m.add_vlm((0, 1), 'course', 2, vote('kitchen'))
    m.add_vlm((0, 1), 'cloud', 2, vote('kitchen'))
    assert m.scene_known((0, 1)) == 'kitchen'        # the top named scene
