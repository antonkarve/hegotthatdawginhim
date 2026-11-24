"""Tests for core/explore.py: goal choice and synthetic exploration (G1)."""

from dataclasses import replace
import math

from arenas import (
    arena_a, arena_b, arena_b_pocket, arena_c, arena_v63, hide, render,
    reveal)
from lite3_mission.core.cells import CellBook, CellParams, cell_of
from lite3_mission.core.explore import (
    CELL, ExploreParams, Explorer, FAILED, FINAL, FRONTIER, GOAL_FAILED,
    NO_PATH, NO_ROOM, REACHED, STAIRS)
from lite3_mission.core.grid import (
    Grid, GridThresholds, Transform2D, safe_mask, wavefront)
from lite3_mission.core.walls import WallParams
import numpy as np
import pytest

PITCH = 1.02
CP = CellParams(pitch=PITCH, inner_margin_m=0.1, min_free_frac=0.25,
                reach_m=0.25, max_attempts=2)
WP = WallParams(pitch=PITCH, band_m=0.15, end_margin_m=0.1,
                wall_min_frac=0.4, open_min_frac=0.6, window_cells=8,
                clear_depth_cells=2, max_arena_cells=30)
TH = GridThresholds()
EP = ExploreParams(cells=CP, walls=WP, thresholds=TH, clearance_m=0.35,
                   min_frontier_size_m=0.3, frontier_search_m=0.5,
                   frontier_penalty_m=0.3, frontier_max_attempts=2,
                   frontier_memory_m=0.3, robot_search_m=0.5,
                   virtual_wall_half_m=0.03)
MAX_STEPS = 120


def _truth_cells_with_goal(spec, truth, tf=Transform2D()):
    """Cells with a goal point reachable from the start on the true map."""
    safe = safe_mask(truth, TH, EP.clearance_m)
    book = CellBook(CP)
    book.update(truth, truth.free(TH), safe, tf, list(spec.cells))
    dist = wavefront(safe, tuple(int(v) for v in truth.to_pixel(tf.x, tf.y)))
    out = set()
    for c in spec.cells:
        if book.goals[c] is None:
            continue
        r, col = truth.to_pixel(*tf.apply(*book.goals[c]))
        if np.isfinite(dist[r, col]):
            out.add(c)
    return out


def _explore(spec, tf=Transform2D(), **explorer_args):
    truth = render(spec, arena_in_world=tf)
    known = np.zeros(truth.shape, dtype=bool)
    ex = Explorer(EP, **explorer_args)
    pos = (tf.x, tf.y)
    goals = []
    for _ in range(MAX_STEPS):
        known = reveal(truth, known, *pos)
        ex.update_map(hide(truth, known), tf)
        ex.observe_pose(*pos)
        g = ex.next_goal(*pos)
        if g is None:
            return ex, goals, truth, True
        goals.append(g)
        pos = (g.x, g.y)
        known = reveal(truth, known, *pos)
        ex.update_map(hide(truth, known), tf)
        ex.observe_pose(*pos)
        ex.report(g, REACHED)
    return ex, goals, truth, False


@pytest.mark.parametrize('spec_fn', [arena_a, arena_b, arena_c])
def test_explores_every_enterable_cell_and_stays_inside(spec_fn):
    spec = spec_fn()
    ex, goals, truth, done = _explore(spec)
    assert done, f'not finished after {MAX_STEPS} goals'
    required = _truth_cells_with_goal(spec, truth)
    assert required - ex.book.passed == set()
    inv = Transform2D().inverse()
    for g in goals:
        ax, ay = inv.apply(g.x, g.y)
        assert cell_of(float(ax), float(ay), PITCH) in spec.cells, g
    assert ex.final_cell == spec.final_cell()
    assert ex.model.opening == spec.opening


def test_rotated_start_pose():
    spec = arena_a()
    tf = Transform2D(1.5, -0.8, 0.5)
    ex, goals, truth, done = _explore(spec, tf)
    assert done
    assert _truth_cells_with_goal(spec, truth, tf) - ex.book.passed == set()
    assert ex.final_cell == spec.final_cell()
    for g in goals:
        ax, ay = tf.inverse().apply(g.x, g.y)
        assert cell_of(float(ax), float(ay), PITCH) in spec.cells, g


def test_pocket_closed_by_prop_stays_inside():
    # A prop next to the side into (3, 0) closes the way into the pocket
    # (2, 1)-(3, 1) and reads as a wall there. The robot covers what it can
    # reach and stays inside; either the opening is confirmed with the right
    # final cell, or (known limitation, when unreachable walls stay unknown)
    # it stays unconfirmed but excluded.
    spec = arena_b_pocket()
    ex, goals, truth, done = _explore(spec)
    assert done
    assert _truth_cells_with_goal(spec, truth) - ex.book.passed == set()
    for g in goals:
        assert cell_of(g.x, g.y, PITCH) in spec.cells, g
    assert spec.opening in ex.model.exclusions()
    assert ex.final_cell in (None, spec.final_cell())


def test_allowed_cells_limit_goals_and_completion():
    # Known lab layout: two dead-end cells left out (e.g. stairs). No goal lands
    # in them, every other enterable cell is passed, and exploration ends.
    spec = arena_a()
    excluded = {(3, -1), (1, 1)}
    allowed = frozenset(spec.cells - excluded)
    ex, goals, truth, done = _explore(spec, allowed_cells=allowed)
    assert done, f'not finished after {MAX_STEPS} goals'
    assert all(g.cell in allowed for g in goals), goals
    required = _truth_cells_with_goal(spec, truth) - excluded
    assert required - ex.book.passed == set()
    assert ex.remaining() == []
    assert not ex.allowed((3, -1)) and ex.allowed((1, 0))
    # Cells outside the layout count as walls: goal points keep the robot
    # clearance from them (a pixel of slack).
    for g in goals:
        for ci, cj in excluded:
            dx = max(abs(g.x - ci * PITCH) - PITCH / 2, 0.0)
            dy = max(abs(g.y - cj * PITCH) - PITCH / 2, 0.0)
            assert np.hypot(dx, dy) >= EP.clearance_m - 0.05, (g, (ci, cj))


def test_no_map_cannot_plan():
    ex = Explorer(EP)
    assert not ex.can_plan(0.0, 0.0)
    assert ex.next_goal(0.0, 0.0) is None
    ex.update_map(render(arena_a()), Transform2D())
    assert ex.can_plan(0.0, 0.0)
    assert not ex.can_plan(50.0, 50.0)          # off the map


def test_plans_from_map_edge_when_just_off_map():
    # Start-up map begins just ahead of the robot (2026-11-24 runs 1 and 3).
    full = render(arena_a())
    cut = int(math.ceil((0.04 - full.origin_x) / full.resolution))
    grid = Grid(full.data[:, cut:].copy(), full.resolution,
                full.origin_x + cut * full.resolution, full.origin_y)
    assert grid.origin_x > 0.0
    ex = Explorer(EP)
    ex.update_map(grid, Transform2D())
    assert ex.can_plan(0.0, 0.0)
    assert ex.next_goal(0.0, 0.0) is not None
    assert not ex.can_plan(grid.origin_x - 1.0, 0.0)   # too far off


# Cells seen but not reached (2026-11-24, run 2).

def test_nothing_unreached_when_every_cell_is_passed():
    ex, _, _, done = _explore(arena_c())
    assert done
    assert ex.unreached(0.0, 0.0) == []


def test_cell_filled_by_a_prop_is_unreached_and_the_lab_floor_is_not():
    # arena_a: the props in (1, 0) and (2, 1) leave no point with the
    # clearance. The lab floor seen through the opening is outside the
    # arena: not listed.
    ex, goals, _, done = _explore(arena_a())
    assert done
    assert ex.unreached(goals[-1].x, goals[-1].y) == [
        ((1, 0), NO_ROOM), ((2, 1), NO_ROOM)]


def test_empty_cell_with_false_hits_is_unreached_not_complete():
    # Run 2: a few false wall pixels left the next cell free but with no
    # point at the clearance, and exploration ended "complete" with two
    # cells passed.
    spec = arena_c()
    truth = render(spec)
    for x in (0.8, 1.02, 1.25):
        for y in (-0.25, 0.0, 0.25):
            r, c = truth.to_pixel(x, y)
            truth.data[r, c] = 100
    ex = Explorer(EP)
    ex.update_map(truth, Transform2D())
    ex.observe_pose(0.0, 0.0)
    assert ex.book.is_cell((1, 0)) and ex.book.goals[(1, 0)] is None
    left = dict(ex.unreached(0.0, 0.0))
    assert left[(1, 0)] == NO_ROOM
    assert (0, 0) not in left
    assert set(left) <= set(spec.cells)


def test_failed_and_cut_off_cells_are_unreached_with_the_reason():
    spec = arena_a()
    ex = Explorer(EP)
    ex.update_map(render(spec), Transform2D())
    ex.observe_pose(0.0, 0.0)
    g = ex.next_goal(0.0, 0.0)
    assert g.kind == CELL
    ex.report(g, FAILED)
    ex.report(g, FAILED)
    left = dict(ex.unreached(0.0, 0.0))
    assert left[g.cell] == GOAL_FAILED
    # The props in (1, 0) and (2, 1) leave no point with the clearance.
    assert left[(2, 1)] == NO_ROOM
    others = {c: why for c, why in left.items()
              if c not in (g.cell, (1, 0), (2, 1))}
    assert others and set(others.values()) == {NO_PATH}


def test_cells_beyond_stairs_not_crossed_are_unreached():
    spec = arena_v63()
    ex = Explorer(EPB, stairs_cells=frozenset({V63_STAIRS}))
    ex.update_map(render(spec), Transform2D())
    left = dict(ex.unreached(0.0, 0.0))
    assert V63_STAIRS not in left
    assert left[(4, 2)] == NO_PATH


def test_failed_cell_goal_blocks_after_attempts():
    spec = arena_a()
    truth = render(spec)
    ex = Explorer(EP)
    ex.update_map(truth, Transform2D())
    g = ex.next_goal(0.0, 0.0)
    assert g.kind == CELL
    ex.report(g, FAILED)
    ex.report(g, FAILED)
    assert g.cell in ex.book.blocked
    g2 = ex.next_goal(0.0, 0.0)
    assert g2 is None or g2.cell != g.cell


def test_reached_cell_passes_although_its_goal_point_moved():
    """A map update may move the goal point after the goal was sent."""
    spec = arena_a()
    truth = render(spec)
    ex = Explorer(EP)
    ex.update_map(truth, Transform2D())
    g = ex.next_goal(0.0, 0.0)
    assert g.kind == CELL
    gx, gy = ex.book.goals[g.cell]
    ex.book.goals[g.cell] = (gx + 0.4, gy)          # moved beyond reach_m
    ex.observe_pose(g.x, g.y)                       # robot at the sent point
    assert g.cell not in ex.book.passed
    ex.report(g, REACHED)
    assert g.cell in ex.book.passed
    assert ex.book.attempts.get(g.cell, 0) == 0
    assert g.cell not in ex.book.blocked


def test_frontier_dropped_after_reached():
    spec = arena_a()
    truth = render(spec)
    known = reveal(truth, np.zeros(truth.shape, dtype=bool), 0.0, 0.0,
                   max_range_m=0.8)
    ex = Explorer(EP)
    ex.update_map(hide(truth, known), Transform2D())
    ex.book.passed.update(ex.book.uncovered())        # leave only frontiers
    g = ex.next_goal(0.0, 0.0)
    assert g is not None and g.kind == FRONTIER
    ex.report(g, REACHED)
    g2 = ex.next_goal(0.0, 0.0)
    assert g2 is None or abs(g2.x - g.x) + abs(g2.y - g.y) > 0.3


def test_configured_final_cell_wins_over_detection():
    ex = Explorer(EP, final_cell_override=(5, 5))
    assert ex.final_cell == (5, 5)
    ex.update_map(render(arena_a()), Transform2D())
    assert ex.detected_final_cell == arena_a().final_cell()
    assert ex.final_cell == (5, 5)
    ex2 = Explorer(EP)
    ex2.update_map(render(arena_a()), Transform2D())
    assert ex2.final_cell == arena_a().final_cell()


# Final cell last and stairs (booklet v6.3).

def test_final_cell_is_the_last_goal():
    spec = arena_a()
    ex, goals, _, done = _explore(spec)
    assert done
    final = spec.final_cell()
    # The run ends in the final cell, even though this arena's final cell
    # was passed earlier, before the opening showed which cell it is.
    assert goals[-1].kind == FINAL and goals[-1].cell == final
    assert [g.kind for g in goals].count(FINAL) == 1
    assert final in ex.book.passed


V63_STAIRS = (4, 1)                     # between (4, 0) and (4, 2)
EPB = replace(EP, walls=replace(WP, max_arena_cells=16, block_short_cells=3,
                                block_long_cells=5, block_max_unknown=3))


def _explore_v63(opening, tf=Transform2D()):
    """Explore arena_v63 with its stairs; cross when a STAIRS goal comes."""
    spec = arena_v63(opening)
    truth = render(spec, arena_in_world=tf)
    known = np.zeros(truth.shape, dtype=bool)
    ex = Explorer(EPB, stairs_cells=frozenset({V63_STAIRS}))
    pos = (tf.x, tf.y)
    goals = []
    for _ in range(MAX_STEPS):
        known = reveal(truth, known, *pos)
        ex.update_map(hide(truth, known), tf)
        ex.observe_pose(*pos)
        g = ex.next_goal(*pos)
        if g is None:
            return ex, goals, True
        goals.append(g)
        pos = (g.x, g.y)
        if g.kind == STAIRS:
            # The crossing ends one cell past the stairs, along the heading.
            pos = (g.x + 2.2 * math.cos(g.yaw), g.y + 2.2 * math.sin(g.yaw))
        known = reveal(truth, known, *pos)
        ex.update_map(hide(truth, known), tf)
        ex.observe_pose(*pos)
        ex.report(g, REACHED)
    return ex, goals, False


@pytest.mark.parametrize('opening', [('v', 5, 2), ('h', 5, 2), ('h', 5, 1)])
def test_v63_run_crosses_the_stairs_once_and_ends_in_the_final_cell(opening):
    ex, goals, done = _explore_v63(opening)
    assert done
    kinds = [g.kind for g in goals]
    assert kinds.count(STAIRS) == 1 and kinds[-1] == FINAL
    stairs = goals[kinds.index(STAIRS)]
    assert stairs.cell == V63_STAIRS
    assert stairs.yaw == pytest.approx(math.pi / 2)      # from (4, 0), +j
    assert stairs.x == pytest.approx(4 * 1.02, abs=0.08)
    assert stairs.y == pytest.approx(0.51 - EPB.lineup_distance_m, abs=0.08)
    # Everything reachable before the stairs is covered first.
    before = {g.cell for g in goals[:kinds.index(STAIRS)]}
    assert (4, 2) not in before and (5, 2) not in before
    assert all(g.cell != V63_STAIRS for g in goals if g.kind != STAIRS)
    assert goals[-1].cell == (5, 2)
    assert ex.book.passed >= set(arena_v63().cells) - {V63_STAIRS}


def test_failed_stairs_sides_are_given_up_one_by_one():
    spec = arena_v63()
    truth = render(spec)
    ex = Explorer(EPB, stairs_cells=frozenset({V63_STAIRS}))
    ex.update_map(truth, Transform2D())
    # Standing in (4, 0) with everything on this side passed.
    for c in spec.cells:
        ex.book.passed.add(c)
    ex.book.passed.discard((4, 2))
    ex.book.passed.discard((5, 2))
    pos = (4 * 1.02, 0.0)
    seen = []
    for _ in range(12):
        g = ex.next_goal(*pos)
        if g is None:
            break
        assert g.kind == STAIRS
        seen.append(round(g.yaw, 2))
        ex.report(g, FAILED)
    else:
        raise AssertionError('stairs offered without end')
    # The open side from (4, 0), heading +j, comes first; then the side
    # behind the wall from (3, 1), heading +i. Each max_attempts times.
    n = CP.max_attempts
    assert seen == [1.57] * n + [0.0] * n


def test_walled_stairs_sides_are_tried_last_and_each_given_up_alone():
    # Stairs cell (2, 0) of arena_v63: wall on its -i side ('v', 1, 0) and
    # on its outer side; open towards (3, 0) and (2, 1). The open sides
    # come first; a side is dropped after max_attempts failures, and when
    # every reachable side has failed no stairs goal is left.
    spec = arena_v63()
    ex = Explorer(EPB, stairs_cells=frozenset({(2, 0)}))
    ex.update_map(render(spec), Transform2D())
    for c in spec.cells:
        ex.book.passed.add(c)
    ex._final_done = True
    seen = []
    for _ in range(12):
        g = ex.next_goal(0.0, 0.0)
        if g is None:
            break
        assert g.kind == STAIRS and g.cell == (2, 0)
        seen.append(round(g.yaw, 2))
        ex.report(g, FAILED)
    else:
        raise AssertionError('stairs offered without end')
    # From (2, 1) heading -j (-pi/2) the far side is the outer wall; from
    # (1, 0) heading +i (0) the near side is the wall. (3, 0) cannot be
    # reached with the stairs cell closed. Each direction appears
    # max_attempts times.
    assert sorted(set(seen)) == [-1.57, 0.0]
    assert all(seen.count(v) == CP.max_attempts for v in set(seen))


def test_no_stairs_goal_from_the_far_side():
    # Driven over the stairs by hand: the robot stands in (4, 2) and the
    # start cell cannot be reached any more, so the stairs are not offered
    # back the other way.
    spec = arena_v63()
    ex = Explorer(EPB, stairs_cells=frozenset({V63_STAIRS}))
    ex.update_map(render(spec), Transform2D())
    for c in spec.cells:
        ex.book.passed.add(c)
    g = ex.next_goal(4 * 1.02, 2 * 1.02)
    assert g is not None and g.kind == FINAL
    ex.report(g, REACHED)
    assert ex.next_goal(5 * 1.02, 2 * 1.02) is None
