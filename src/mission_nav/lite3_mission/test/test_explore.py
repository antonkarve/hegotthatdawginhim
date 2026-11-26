"""Tests for core/explore.py: goal choice and synthetic exploration (G1)."""

from dataclasses import replace
import math

from arenas import (
    arena_a, arena_b, arena_b_pocket, arena_c, arena_pipe, arena_v63,
    ArenaSpec, hide, rect, render, reveal)
from lite3_mission.core.cells import CellBook, CellParams, cell_of
from lite3_mission.core.explore import (
    CELL, CURTAIN, ExploreParams, Explorer, FAILED, FINAL, FRONTIER, Goal,
    GOAL_FAILED, NO_PATH, NO_ROOM, NOT_CROSSED, REACHED, STAIRS, TERRAIN)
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


def _explore(spec, tf=Transform2D(), params=EP, **explorer_args):
    truth = render(spec, arena_in_world=tf)
    known = np.zeros(truth.shape, dtype=bool)
    ex = Explorer(params, **explorer_args)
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


def test_retry_written_off_makes_failed_cells_goals_again():
    """The operator's start after ending short retries the cells once."""
    spec = arena_a()
    ex = Explorer(EP)
    ex.update_map(render(spec), Transform2D())
    g = ex.next_goal(0.0, 0.0)
    assert g.kind == CELL
    ex.report(g, FAILED)
    ex.report(g, FAILED)
    assert g.cell in ex.book.blocked
    assert dict(ex.unreached(0.0, 0.0))[g.cell] == GOAL_FAILED
    assert ex.retry_written_off() == [g.cell]
    assert g.cell not in ex.book.blocked
    assert g.cell in ex.book.uncovered()
    assert ex.retry_written_off() == []
    # Two more failures write it off again.
    ex.report(g, FAILED)
    assert g.cell not in ex.book.blocked
    ex.report(g, FAILED)
    assert g.cell in ex.book.blocked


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


def _final_short_of_the_middle(tol):
    # As after the stairs: every cell passed, the first final goal set
    # while the final cell was hardly mapped, 0.3 m short of its middle.
    spec = arena_v63()
    ex = Explorer(replace(EPB, final_centre_tol_m=tol),
                  stairs_cells=frozenset({V63_STAIRS}))
    ex.update_map(render(spec), Transform2D())
    for c in spec.cells:
        ex.book.passed.add(c)
    g = ex.next_goal(4 * 1.02, 2 * 1.02)
    assert g is not None and g.kind == FINAL and g.cell == (5, 2)
    return ex, replace(g, x=g.x - 0.3)


def test_final_goal_short_of_the_middle_is_followed_by_another():
    ex, short = _final_short_of_the_middle(0.08)
    ex.report(short, REACHED)
    g = ex.next_goal(short.x, short.y)
    assert g is not None and g.kind == FINAL
    assert (g.x, g.y) == pytest.approx((5 * 1.02, 2 * 1.02), abs=0.06)
    ex.report(g, REACHED)
    assert ex.next_goal(g.x, g.y) is None


def test_final_goal_no_nearer_the_middle_ends_the_run():
    # The middle cannot be reached (the nearest safe point stays where it
    # is): the second arrival ends the run.
    ex, short = _final_short_of_the_middle(0.08)
    ex.report(short, REACHED)
    ex.report(short, REACHED)
    assert ex.next_goal(short.x, short.y) is None


def test_final_goal_anywhere_in_the_cell_ends_the_run_when_switched_off():
    ex, short = _final_short_of_the_middle(0.0)
    ex.report(short, REACHED)
    assert ex.next_goal(short.x, short.y) is None


# Final boundary hint: the red tape across the final cell's opening
# (docs/SPEC.md 7.3, 2026-11-25). arena_pipe: (0, 0) .. (3, 0), open beyond
# (3, 0), so the tape lies on x = 3.57 between (3, 0) and (4, 0).

TAPE = ((3, 0), (4, 0), (3.57, 0.0))


def _pipe_with_tape(tape=TAPE, tf=Transform2D()):
    ex = Explorer(EP, final_boundary=tape)
    ex.update_map(render(arena_pipe(), arena_in_world=tf), tf)
    return ex


def test_final_boundary_names_the_final_cell_and_its_goal():
    ex = _pipe_with_tape()
    assert ex.final_cell == (3, 0)
    # 0.51 m short of the tape: the middle of the final cell.
    assert ex.book.goals[(3, 0)] == pytest.approx((3.06, 0.0), abs=0.03)
    # Facing the tape.
    assert ex.final_heading() == pytest.approx(0.0)


def test_final_goal_follows_the_measured_tape_not_the_grid():
    # The tape measured 0.1 m beyond the grid's boundary (map drift).
    ex = _pipe_with_tape(((3, 0), (4, 0), (3.67, 0.0)))
    assert ex.book.goals[(3, 0)] == pytest.approx((3.16, 0.0), abs=0.03)


def test_final_boundary_is_never_crossed():
    ex = _pipe_with_tape()
    for c in [(0, 0), (1, 0), (2, 0)]:
        ex.book.passed.add(c)
    seen = set()
    for _ in range(MAX_STEPS):
        g = ex.next_goal(2.04, 0.0)
        if g is None:
            break
        seen.add(g.cell)
        assert g.x < 3.57 - 0.3, g
        ex.report(g, REACHED)
    assert (3, 0) in seen and (4, 0) not in seen


def test_final_boundary_with_the_arena_turned_in_the_map():
    tf = Transform2D(1.5, -0.8, math.pi / 2)
    ex = _pipe_with_tape(tf=tf)
    assert ex.book.goals[(3, 0)] == pytest.approx((3.06, 0.0), abs=0.04)
    assert ex.final_heading() == pytest.approx(math.pi / 2)


def test_lab_final_cell_setting_wins_over_the_tape():
    ex = Explorer(EP, final_boundary=TAPE, final_cell_override=(2, 0))
    ex.update_map(render(arena_pipe()), Transform2D())
    assert ex.final_cell == (2, 0)


# Dead ends (owner, 2026-11-25): never so deep that turning is not possible.

SETBACK = replace(EP, dead_end_setback_m=0.15)
L_SHAPE = ArenaSpec(cells=frozenset({(0, 0), (1, 0), (1, 1), (1, 2)}),
                    opening=('h', 1, 2))


def test_dead_end_goal_is_set_back_towards_the_way_out():
    # (0, 0) is closed on three sides and open towards +x; (1, 0) is a
    # corner, (1, 1) a corridor, (1, 2) the final cell.
    ex = Explorer(SETBACK, final_cell_override=(1, 2))
    ex.update_map(render(L_SHAPE), Transform2D())
    assert ex.book.goals[(0, 0)] == pytest.approx((0.15, 0.0), abs=0.03)
    assert ex.book.goals[(1, 0)] == pytest.approx((1.02, 0.0), abs=0.03)
    assert ex.book.goals[(1, 1)] == pytest.approx((1.02, 1.02), abs=0.03)
    # The run ends in the middle of the final cell.
    assert ex.book.goals[(1, 2)] == pytest.approx((1.02, 2.04), abs=0.03)
    # Standing at the start, in that dead end, the cell counts as passed.
    assert (0, 0) in ex.observe_pose(0.0, 0.0)


def test_dead_end_goal_follows_the_arena_in_the_map():
    tf = Transform2D(1.5, -0.8, math.pi / 2)
    ex = Explorer(SETBACK, final_cell_override=(1, 2))
    ex.update_map(render(L_SHAPE, arena_in_world=tf), tf)
    assert ex.book.goals[(0, 0)] == pytest.approx((0.15, 0.0), abs=0.04)


def test_dead_end_is_explored_to_the_end_with_the_setback():
    ex, goals, pos, done = _explore_doors(
        L_SHAPE, final_cell_override=(1, 2), params=SETBACK)
    assert done and L_SHAPE.cells <= ex.book.passed
    assert goals[-1].kind == FINAL


def test_no_setback_while_a_side_is_not_mapped():
    grid = render(L_SHAPE)
    r, c = grid.to_pixel(-0.51, 0.0)
    grid.data[:, :c + 3] = -1                   # the far wall not seen yet
    ex = Explorer(SETBACK, final_cell_override=(1, 2))
    ex.update_map(grid, Transform2D())
    g = ex.book.goals[(0, 0)]
    assert g is None or g[0] < 0.1


PIPE_POCKET = ArenaSpec(cells=frozenset({(0, 0), (1, 0), (2, 0), (0, 1)}),
                        opening=('h', 0, 1))


def test_terrain_cell_walked_through_before_is_not_crossed_for_itself():
    # (1, 0) was walked through before it was reported as terrain, and the
    # dead end behind it, (2, 0), has been passed: nothing to cross for.
    ex = Explorer(SETBACK, terrain_cells=frozenset({(1, 0)}),
                  final_cell_override=(0, 1))
    ex.update_map(render(PIPE_POCKET), Transform2D())
    ex.book.passed |= {(0, 0), (1, 0), (2, 0)}
    g = ex.next_goal(0.0, 0.0)
    assert g is not None and g.kind == FINAL


def test_terrain_crossing_into_a_dead_end_stops_short_of_its_centre():
    ex = Explorer(SETBACK, terrain_cells=frozenset({(1, 0)}),
                  final_cell_override=(0, 1))
    ex.update_map(render(PIPE_POCKET), Transform2D())
    ex.book.passed |= {(0, 0)}
    g = ex.next_goal(0.0, 0.0)
    assert g is not None and g.kind == TERRAIN
    assert g.route[0] == pytest.approx((0.0, 0.0))
    assert g.route[-1] == pytest.approx((2.04 - 0.15, 0.0))


# Terrain cells and curtains (PLAN_P5_MISSION_NAV.md, P5-D3 to D5, D8).

def _explore_doors(spec, max_steps=MAX_STEPS, fail=None, params=EP,
                   **explorer_args):
    """
    Explore with terrain cells and curtains; walk each crossing's route.

    A curtain side is a wall in the truth grid, as the lidar maps it. fail:
    goals for which fail(goal) is true are reported failed and not walked.
    """
    truth = render(spec)
    known = np.zeros(truth.shape, dtype=bool)
    ex = Explorer(params, **explorer_args)
    pos = (0.0, 0.0)
    goals = []
    for _ in range(max_steps):
        known = reveal(truth, known, *pos)
        ex.update_map(hide(truth, known), Transform2D())
        ex.observe_pose(*pos)
        g = ex.next_goal(*pos)
        if g is None:
            return ex, goals, pos, True
        goals.append(g)
        if fail is not None and fail(g):
            ex.report(g, FAILED)
            continue
        pos = g.route[-1] if g.kind in (TERRAIN, CURTAIN) else (g.x, g.y)
        known = reveal(truth, known, *pos)
        ex.update_map(hide(truth, known), Transform2D())
        ex.observe_pose(*pos)
        ex.report(g, REACHED)
    return ex, goals, pos, False


def _cells_of(route):
    return [cell_of(x, y, PITCH) for x, y in route]


def test_terrain_cell_is_crossed_straight_by_a_route_not_by_goals():
    # arena_pipe: (0, 0) start, (1, 0) terrain, (2, 0), (3, 0) final.
    ex, goals, pos, done = _explore_doors(
        arena_pipe(), terrain_cells=frozenset({(1, 0)}),
        final_cell_override=(3, 0))
    assert done
    terrain = [g for g in goals if g.kind == TERRAIN]
    assert len(terrain) == 1
    g = terrain[0]
    assert g.cell == (1, 0) and g.yaw == pytest.approx(0.0)
    assert (g.x, g.y) == pytest.approx((0.0, 0.0), abs=0.06)
    assert _cells_of(g.route) == [(0, 0), (2, 0)]
    assert g.route[0] == pytest.approx((0.0, 0.0))
    assert g.route[1] == pytest.approx((2.04, 0.0))
    # No Nav2 goal inside the terrain cell, and the run ends in the final
    # cell beyond it with the terrain cell counted as passed.
    assert all(cell_of(g.x, g.y, PITCH) != (1, 0) for g in goals)
    assert goals[-1].kind == FINAL and goals[-1].cell == (3, 0)
    assert {(0, 0), (1, 0), (2, 0), (3, 0)} <= ex.book.passed
    assert ex.unreached(*pos) == []


def test_terrain_cell_with_a_turn_at_its_centre():
    # (0, 0) -> terrain (1, 0) -> north to (1, 1), (1, 2): the east side of
    # the terrain cell is a wall, so the way out is to the left.
    spec = ArenaSpec(cells=frozenset({(0, 0), (1, 0), (1, 1), (1, 2)}),
                     opening=('h', 1, 2))
    ex, goals, pos, done = _explore_doors(
        spec, terrain_cells=frozenset({(1, 0)}), final_cell_override=(1, 2))
    assert done
    terrain = [g for g in goals if g.kind == TERRAIN]
    assert len(terrain) == 1
    assert _cells_of(terrain[0].route) == [(0, 0), (1, 0), (1, 1)]
    assert terrain[0].route[1] == pytest.approx((1.02, 0.0))
    assert goals[-1].kind == FINAL
    assert spec.cells <= ex.book.passed


@pytest.mark.parametrize('shift', [0.0, 0.12, -0.12])
def test_terrain_cell_beyond_the_outer_wall_is_not_walked_into(shift):
    # A terrain cell reported outside the arena (a false hint, or the cell
    # behind a false curtain: integrated simulation, 2026-11-25): every
    # way into it is through the outer wall. Also with the map 0.12 m off
    # the cell grid, as seen at the far side of a simulated arena.
    spec = arena_pipe()
    ex = Explorer(EP, terrain_cells=frozenset({(0, 1), (-1, 0)}))
    ex.update_map(render(spec), Transform2D(shift, shift, 0.0))
    ex.observe_pose(0.0, 0.0)
    for _ in range(MAX_STEPS):
        g = ex.next_goal(0.0, 0.0)
        if g is None:
            break
        assert g.kind != TERRAIN, g
        ex.report(g, REACHED)


TEE = ArenaSpec(cells=frozenset({(0, 0), (1, 0), (2, 0), (1, 1)}),
                opening=('v', 2, 0))


def test_terrain_open_ahead_and_to_the_side_goes_straight_first():
    # Work beyond both exits: straight on, the cheaper route.
    ex = Explorer(EP, terrain_cells=frozenset({(1, 0)}))
    ex.update_map(render(TEE), Transform2D())
    ex.observe_pose(0.0, 0.0)
    g = ex.next_goal(0.0, 0.0)
    assert g.kind == TERRAIN
    assert _cells_of(g.route) == [(0, 0), (2, 0)]


def test_terrain_turns_to_the_side_with_work_left():
    # Turning on a terrain cell is allowed since the pipe left the course
    # (owner, 2026-11-25). Straight on, (2, 0) is done; the final cell is
    # to the side: the route turns at the centre of the terrain cell.
    ex = Explorer(EP, terrain_cells=frozenset({(1, 0)}),
                  final_cell_override=(1, 1))
    ex.update_map(render(TEE), Transform2D())
    ex.observe_pose(2 * PITCH, 0.0)
    ex.observe_pose(0.0, 0.0)
    g = ex.next_goal(0.0, 0.0)
    assert g.kind == TERRAIN
    assert _cells_of(g.route) == [(0, 0), (1, 0), (1, 1)]


def test_terrain_is_crossed_back_when_work_is_left_on_the_near_side():
    # The final cell (0, 1) is on the start side; (2, 0) lies beyond the
    # terrain cell. Out, cover (2, 0), back, then the final cell.
    spec = ArenaSpec(cells=frozenset({(0, 0), (0, 1), (1, 0), (2, 0)}),
                     opening=('h', 0, 1))
    ex, goals, pos, done = _explore_doors(
        spec, terrain_cells=frozenset({(1, 0)}), final_cell_override=(0, 1))
    assert done
    terrain = [g for g in goals if g.kind == TERRAIN]
    assert [_cells_of(g.route) for g in terrain] == [
        [(0, 0), (2, 0)], [(2, 0), (0, 0)]]
    assert terrain[1].yaw == pytest.approx(math.pi)
    assert goals[-1].kind == FINAL and goals[-1].cell == (0, 1)
    assert spec.cells <= ex.book.passed
    # Nothing is left: no further crossing either way.
    assert ex.next_goal(*pos) is None


def test_failed_terrain_crossing_is_given_up_and_reported():
    ex, goals, pos, done = _explore_doors(
        arena_pipe(), terrain_cells=frozenset({(1, 0)}),
        final_cell_override=(3, 0), fail=lambda g: g.kind == TERRAIN)
    assert done
    assert [g.kind for g in goals].count(TERRAIN) == CP.max_attempts
    left = dict(ex.unreached(*pos))
    assert left[(1, 0)] == NOT_CROSSED
    assert (2, 0) not in ex.book.passed


def test_no_terrain_goal_through_a_walled_side_or_onto_stairs():
    # Terrain cell (1, 0) with a wall on its far side and none to turn to:
    # no way through.
    spec = ArenaSpec(cells=frozenset({(0, 0), (1, 0)}), opening=('h', 0, 0))
    ex = Explorer(EP, terrain_cells=frozenset({(1, 0)}),
                  final_cell_override=(0, 0))
    ex.update_map(render(spec), Transform2D())
    ex.observe_pose(0.0, 0.0)
    g = ex.next_goal(0.0, 0.0)
    assert g is None or g.kind != TERRAIN
    # A stairs cell beyond the terrain cell is not a place to come out.
    ex = Explorer(EP, terrain_cells=frozenset({(1, 0)}),
                  stairs_cells=frozenset({(2, 0)}))
    ex.update_map(render(arena_pipe()), Transform2D())
    g = ex.next_goal(0.0, 0.0)
    assert g is None or g.kind != TERRAIN


CURTAIN_SIDE = ((1, 0), (2, 0))


def _curtain_arena(opening):
    return ArenaSpec(cells=frozenset({(0, 0), (1, 0), (2, 0), (3, 0)}),
                     opening=opening, interior_walls={('v', 1, 0)})


def test_curtain_mapped_as_a_wall_is_pushed_through_once():
    ex, goals, pos, done = _explore_doors(
        _curtain_arena(('v', 3, 0)), final_cell_override=(3, 0),
        curtain_sides=frozenset({CURTAIN_SIDE}))
    assert done
    curtain = [g for g in goals if g.kind == CURTAIN]
    assert len(curtain) == 1
    g = curtain[0]
    assert _cells_of(g.route) == [(1, 0), (2, 0)]
    assert g.yaw == pytest.approx(0.0)
    assert (g.x, g.y) == pytest.approx((1.02, 0.0), abs=0.06)
    assert goals[-1].kind == FINAL and goals[-1].cell == (3, 0)
    assert {(0, 0), (1, 0), (2, 0), (3, 0)} <= ex.book.passed


def test_curtain_is_pushed_as_soon_as_one_side_is_explored():
    """Owner, 2026-11-27: one side explored, the robot goes through."""
    # A corridor (0, 0) to (3, 0) with the curtain after (1, 0), and a branch
    # (1, 1), (1, 2) off the cell before the curtain.
    spec = ArenaSpec(
        cells=frozenset({(0, 0), (1, 0), (2, 0), (3, 0), (1, 1), (1, 2)}),
        opening=('v', 3, 0), interior_walls={('v', 1, 0)})
    args = dict(final_cell_override=(3, 0),
                curtain_sides=frozenset({CURTAIN_SIDE}))
    ex, goals, pos, done = _explore_doors(
        spec, params=replace(EP, curtain_early=True), **args)
    assert done
    kinds = [(g.kind, g.cell) for g in goals]
    k = [i for i, g in enumerate(goals) if g.kind == CURTAIN]
    assert len(k) >= 1
    # The push comes straight after (1, 0), before the branch.
    assert kinds[k[0] - 1][1] == (1, 0)
    assert (1, 1) not in [c for _, c in kinds[:k[0]]]
    assert {(0, 0), (1, 0), (2, 0), (3, 0), (1, 1), (1, 2)} <= ex.book.passed
    assert goals[-1].kind == FINAL
    # Without it the curtain waits until nothing else is left.
    ex, goals, pos, done = _explore_doors(spec, **args)
    assert done
    k = [i for i, g in enumerate(goals) if g.kind == CURTAIN]
    cells_before = [g.cell for g in goals[:k[0]]]
    assert (1, 1) in cells_before and (1, 2) in cells_before


def test_robot_standing_beside_a_curtain_goes_through_at_once():
    """Driven by hand to the cell before the curtain, then started."""
    spec = ArenaSpec(
        cells=frozenset({(0, 0), (1, 0), (2, 0), (3, 0), (1, 1), (1, 2)}),
        opening=('v', 3, 0), interior_walls={('v', 1, 0)})
    ex = Explorer(replace(EP, curtain_early=True),
                  final_cell_override=(3, 0),
                  curtain_sides=frozenset({CURTAIN_SIDE}))
    ex.update_map(render(spec), Transform2D())
    # Off the centre of (1, 0): the cell is not passed, and other cells
    # are still to do.
    pos = (1.02 + 0.3, 0.3)
    assert (1, 0) not in ex.book.passed
    g = ex.next_goal(*pos)
    assert g.kind == CURTAIN and _cells_of(g.route) == [(1, 0), (2, 0)]
    # Through: both cells count as explored. The side branch is still to
    # do and lies behind the curtain, so the way back comes only now, with
    # nothing else left on this side but the final cell.
    ex.report(g, REACHED)
    assert {(1, 0), (2, 0)} <= ex.book.passed
    # With nothing left behind the curtain the robot is not sent back.
    ex = Explorer(replace(EP, curtain_early=True),
                  final_cell_override=(3, 0),
                  curtain_sides=frozenset({CURTAIN_SIDE}))
    ex.update_map(render(_curtain_arena(('v', 3, 0))), Transform2D())
    ex.observe_pose(0.0, 0.0)
    g = ex.next_goal(1.02 + 0.3, 0.3)
    assert g.kind == CURTAIN
    ex.report(g, REACHED)
    g = ex.next_goal(2.04, 0.0)
    assert g is not None and g.kind == FINAL
    # Standing on the far side instead: through from there.
    ex = Explorer(replace(EP, curtain_early=True),
                  final_cell_override=(3, 0),
                  curtain_sides=frozenset({CURTAIN_SIDE}))
    ex.update_map(render(spec), Transform2D())
    g = ex.next_goal(2.04, 0.1)
    assert g.kind == CURTAIN and _cells_of(g.route) == [(2, 0), (1, 0)]


def test_no_early_curtain_from_a_cell_not_explored_or_into_one_that_is():
    spec = _curtain_arena(('v', 3, 0))
    ex = Explorer(replace(EP, curtain_early=True),
                  final_cell_override=(3, 0),
                  curtain_sides=frozenset({CURTAIN_SIDE}))
    ex.update_map(render(spec), Transform2D())
    ex.observe_pose(0.0, 0.0)
    # (1, 0) is not passed yet: the cell goal comes first.
    g = ex.next_goal(0.0, 0.0)
    assert g.kind != CURTAIN and g.cell == (1, 0)


def test_curtain_is_pushed_back_through_for_the_final_cell():
    spec = ArenaSpec(cells=frozenset({(0, 0), (0, 1), (1, 0), (2, 0)}),
                     opening=('h', 0, 1), interior_walls={('v', 1, 0)})
    ex, goals, pos, done = _explore_doors(
        spec, final_cell_override=(0, 1),
        curtain_sides=frozenset({CURTAIN_SIDE}))
    assert done
    curtain = [g for g in goals if g.kind == CURTAIN]
    assert [_cells_of(g.route) for g in curtain] == [
        [(1, 0), (2, 0)], [(2, 0), (1, 0)]]
    assert goals[-1].kind == FINAL and goals[-1].cell == (0, 1)


def test_curtain_not_in_the_map_or_failed_is_not_pushed():
    # The side reads open (the lidar does not see this curtain): Nav2
    # drives through as through any open side.
    spec = ArenaSpec(cells=frozenset({(0, 0), (1, 0), (2, 0), (3, 0)}),
                     opening=('v', 3, 0))
    ex, goals, _, done = _explore_doors(
        spec, final_cell_override=(3, 0),
        curtain_sides=frozenset({CURTAIN_SIDE}))
    assert done and all(g.kind != CURTAIN for g in goals)
    # Each side of a curtain is given up after max_attempts failures.
    ex, goals, pos, done = _explore_doors(
        _curtain_arena(('v', 3, 0)), final_cell_override=(3, 0),
        curtain_sides=frozenset({CURTAIN_SIDE}),
        fail=lambda g: g.kind == CURTAIN)
    assert done
    assert [g.kind for g in goals].count(CURTAIN) == CP.max_attempts
    assert (2, 0) not in ex.book.passed


def test_a_wall_without_a_curtain_hint_is_never_pushed():
    ex, goals, _, done = _explore_doors(
        _curtain_arena(('v', 3, 0)), final_cell_override=(3, 0))
    assert done and all(g.kind != CURTAIN for g in goals)


# Stairs sides without the ToF: no walled side, no second try after a refusal.

def _v63_before_stairs(params):
    """Return an explorer standing in (4, 0) with only the stairs left."""
    spec = arena_v63()
    ex = Explorer(params, stairs_cells=frozenset({V63_STAIRS}))
    ex.update_map(render(spec), Transform2D())
    for c in spec.cells:
        ex.book.passed.add(c)
    ex.book.passed.discard((4, 2))
    ex.book.passed.discard((5, 2))
    return ex


def test_walled_stairs_sides_are_never_offered_when_switched_off():
    # As test_failed_stairs_sides_are_given_up_one_by_one, but the side
    # behind the wall from (3, 1) is not offered after the open one.
    ex = _v63_before_stairs(replace(EPB, stairs_walled_sides=False))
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
    assert seen == [1.57] * CP.max_attempts


def test_no_stairs_goal_when_every_reachable_side_is_walled():
    # Stairs cell (2, 0) of arena_v63: both reachable sides have a wall on
    # their line or on the way out (see the walled-sides test above).
    spec = arena_v63()
    ex = Explorer(replace(EPB, stairs_walled_sides=False),
                  stairs_cells=frozenset({(2, 0)}))
    ex.update_map(render(spec), Transform2D())
    for c in spec.cells:
        ex.book.passed.add(c)
    ex._final_done = True
    assert ex.next_goal(0.0, 0.0) is None


def test_stairs_side_refused_at_the_lineup_point_is_given_up_at_once():
    ex = _v63_before_stairs(replace(EPB, stairs_refused_within_m=0.25))
    pos = (4 * 1.02, 0.0)
    g = ex.next_goal(*pos)
    assert g.kind == STAIRS and round(g.yaw, 2) == 1.57
    # The robot stands 0.1 m from the line-up goal: the crossing refused.
    ex.report(g, FAILED, (g.x + 0.1, g.y))
    g2 = ex.next_goal(*pos)
    assert g2 is None or round(g2.yaw, 2) != 1.57


def test_stairs_approach_failed_far_away_is_tried_again():
    ex = _v63_before_stairs(replace(EPB, stairs_refused_within_m=0.25))
    pos = (4 * 1.02, 0.0)
    g = ex.next_goal(*pos)
    assert g.kind == STAIRS
    # Nav2 gave up 0.6 m short: the approach failed, not the crossing.
    ex.report(g, FAILED, (g.x - 0.6, g.y))
    g2 = ex.next_goal(*pos)
    assert g2 is not None and g2.kind == STAIRS
    assert round(g2.yaw, 2) == round(g.yaw, 2)


def test_stairs_approach_lost_on_the_way_goes_back_to_a_cell_first():
    # Competition simulation, 2026-11-26: stuck 1.5 m short of the line-up
    # point, the approach was tried again from there and lost again.
    ex = _v63_before_stairs(replace(EPB, stairs_refused_within_m=0.25,
                                    stairs_retry_from_cell=True))
    pos = (4 * 1.02, 0.0)
    g = ex.next_goal(*pos)
    assert g.kind == STAIRS
    stuck = (g.x - 1.5, g.y)
    ex.report(g, FAILED, stuck)
    back = ex.next_goal(*stuck)
    assert back.kind == CELL and ex.is_back_goal(back)
    assert back.cell in ex.book.passed and back.cell != V63_STAIRS
    assert math.hypot(back.x - stuck[0], back.y - stuck[1]) >= 0.3
    # The nearest such cell: no passed cell's goal point is nearer.
    for idx in ex.book.passed - {V63_STAIRS}:
        gp = ex.book.goals.get(idx)
        if gp is not None:
            d = math.hypot(gp[0] - stuck[0], gp[1] - stuck[1])
            assert d < 0.3 or d >= math.hypot(back.x - stuck[0],
                                              back.y - stuck[1]) - 1e-6
    ex.report(back, REACHED, (back.x, back.y))
    g2 = ex.next_goal(back.x, back.y)
    assert g2.kind == STAIRS and round(g2.yaw, 2) == round(g.yaw, 2)
    # The attempt counted as before: lost again, the side is given up.
    ex.report(g2, FAILED, (g2.x - 1.5, g2.y))
    back2 = ex.next_goal(g2.x - 1.5, g2.y)
    assert ex.is_back_goal(back2)
    ex.report(back2, REACHED, (back2.x, back2.y))
    g3 = ex.next_goal(back2.x, back2.y)
    assert g3 is None or round(g3.yaw, 2) != round(g.yaw, 2)


def test_failed_way_back_does_not_count_and_the_stairs_come_next():
    ex = _v63_before_stairs(replace(EPB, stairs_refused_within_m=0.25,
                                    stairs_retry_from_cell=True))
    pos = (4 * 1.02, 0.0)
    g = ex.next_goal(*pos)
    stuck = (g.x - 1.5, g.y)
    ex.report(g, FAILED, stuck)
    back = ex.next_goal(*stuck)
    attempts = dict(ex.book.attempts)
    ex.report(back, FAILED, stuck)
    assert not ex.is_back_goal(back)                # served once
    assert ex.book.attempts == attempts             # not against the cell
    g2 = ex.next_goal(*stuck)
    assert g2.kind == STAIRS and round(g2.yaw, 2) == round(g.yaw, 2)


def test_no_way_back_when_refused_at_the_lineup_point_or_switched_off():
    for params, at in ((replace(EPB, stairs_refused_within_m=0.25,
                                stairs_retry_from_cell=True), 0.1),
                       (replace(EPB, stairs_refused_within_m=0.25), 1.5)):
        ex = _v63_before_stairs(params)
        pos = (4 * 1.02, 0.0)
        g = ex.next_goal(*pos)
        ex.report(g, FAILED, (g.x - at, g.y))
        g2 = ex.next_goal(g.x - at, g.y)
        assert g2 is None or g2.kind == STAIRS


def test_another_goal_reached_cancels_the_way_back():
    ex = _v63_before_stairs(replace(EPB, stairs_refused_within_m=0.25,
                                    stairs_retry_from_cell=True))
    pos = (4 * 1.02, 0.0)
    g = ex.next_goal(*pos)
    ex.report(g, FAILED, (g.x - 1.5, g.y))
    ex.report(Goal(CELL, 0.0, 0.0, 0.0, (0, 0), 0.0), REACHED, (0.0, 0.0))
    g2 = ex.next_goal(0.0, 0.0)
    assert g2 is not None and g2.kind == STAIRS


def test_way_to_the_stairs_turns_in_cell_centres():
    # Competition simulation, 2026-11-26: from (0, 1) Nav2's shortest path
    # turned at the wall ends of the one-cell gap into (2, 0) and wedged.
    ex = _v63_before_stairs(replace(EPB, stairs_route_via_centres=True))
    pos = (0.0, 1.02)
    seen = []
    for _ in range(6):
        g = ex.next_goal(*pos)
        if g.kind == STAIRS:
            break
        assert ex.is_via_goal(g) and g.kind == CELL
        assert ex.via_target() == V63_STAIRS
        # In the cell's centre, facing the next leg.
        assert math.hypot(g.x - g.cell[0] * 1.02, g.y - g.cell[1] * 1.02) < 0.1
        seen.append((g.cell, round(math.degrees(g.yaw))))
        ex.report(g, REACHED, (g.x, g.y))
        pos = (g.x, g.y)
    else:
        raise AssertionError('no stairs goal after the turns')
    assert seen == [((2, 1), -90), ((2, 0), 0)]
    assert g.kind == STAIRS and g.cell == V63_STAIRS


def test_no_turn_goals_when_switched_off_or_on_a_straight_way():
    ex = _v63_before_stairs(EPB)
    assert ex.next_goal(0.0, 1.02).kind == STAIRS
    ex = _v63_before_stairs(replace(EPB, stairs_route_via_centres=True))
    assert ex.next_goal(4 * 1.02, 0.0).kind == STAIRS     # in the line-up cell
    assert ex.next_goal(3 * 1.02, 0.0).kind == STAIRS     # straight on to it


def test_failed_turn_goal_means_a_direct_approach_and_does_not_count():
    ex = _v63_before_stairs(replace(EPB, stairs_route_via_centres=True))
    g = ex.next_goal(0.0, 1.02)
    assert ex.is_via_goal(g)
    attempts = dict(ex.book.attempts)
    ex.report(g, FAILED, (1.0, 1.02))
    assert ex.book.attempts == attempts
    g2 = ex.next_goal(1.0, 1.02)
    assert g2.kind == STAIRS


def test_way_to_a_pocket_beside_the_robot_turns_in_cell_centres():
    # Competition simulation, 2026-11-26: from the pocket (3, 2) the pocket
    # (3, 1) beside it is a hairpin round the wall end (2.55, 1.53).
    spec = arena_v63()
    ex = Explorer(replace(EPB, cell_route_via_centres=True))
    ex.update_map(render(spec), Transform2D())
    for c in spec.cells:
        ex.book.passed.add(c)
    ex.book.passed.discard((3, 1))
    pos = (3 * 1.02, 2 * 1.02)
    seen = []
    for _ in range(6):
        g = ex.next_goal(*pos)
        if not ex.is_via_goal(g):
            break
        assert ex.via_target() == (3, 1) and not ex.via_to_stairs()
        seen.append((g.cell, round(math.degrees(g.yaw))))
        ex.report(g, REACHED, (g.x, g.y))
        pos = (g.x, g.y)
    assert seen == [((2, 2), -90), ((2, 1), 0)]
    assert g.kind == CELL and g.cell == (3, 1)


def test_cell_goal_straight_ahead_or_switched_off_has_no_turn_goal():
    spec = arena_v63()
    for params, pos in ((replace(EPB, cell_route_via_centres=True),
                         (2 * 1.02, 1.02)),
                        (EPB, (3 * 1.02, 2 * 1.02))):
        ex = Explorer(params)
        ex.update_map(render(spec), Transform2D())
        for c in spec.cells:
            ex.book.passed.add(c)
        ex.book.passed.discard((3, 1))
        g = ex.next_goal(*pos)
        assert g.kind == CELL and g.cell == (3, 1) and not ex.is_via_goal(g)


def test_failed_turn_goal_to_a_cell_means_a_direct_goal():
    spec = arena_v63()
    ex = Explorer(replace(EPB, cell_route_via_centres=True))
    ex.update_map(render(spec), Transform2D())
    for c in spec.cells:
        ex.book.passed.add(c)
    ex.book.passed.discard((3, 1))
    pos = (3 * 1.02, 2 * 1.02)
    g = ex.next_goal(*pos)
    assert ex.is_via_goal(g)
    attempts = dict(ex.book.attempts)
    ex.report(g, FAILED, pos)
    assert ex.book.attempts == attempts
    g2 = ex.next_goal(*pos)
    assert g2.cell == (3, 1) and not ex.is_via_goal(g2)


def test_stairs_refusal_rule_off_by_default():
    ex = _v63_before_stairs(EPB)
    pos = (4 * 1.02, 0.0)
    g = ex.next_goal(*pos)
    ex.report(g, FAILED, (g.x, g.y))
    g2 = ex.next_goal(*pos)
    assert g2 is not None and round(g2.yaw, 2) == round(g.yaw, 2)


# The robot ends facing the final cell's opening (owner, 2026-11-25).

def test_final_heading_faces_the_detected_opening():
    ex, _, _, done = _explore(arena_a())        # opening east of (3, 1)
    assert done
    assert ex.final_heading() == pytest.approx(0.0)
    ex, _, _, done = _explore(arena_c())        # opening south of (1, 0)
    assert done
    assert ex.final_heading() == pytest.approx(-math.pi / 2)
    tf = Transform2D(1.5, -0.8, 0.5)            # arena turned in the map
    ex, _, _, done = _explore(arena_a(), tf)
    assert done
    assert ex.final_heading() == pytest.approx(0.5)


@pytest.mark.parametrize('opening, yaw', [
    (('v', 5, 2), 0.0), (('h', 5, 2), math.pi / 2),
    (('h', 5, 1), -math.pi / 2)])
def test_final_heading_from_the_arena_shape(opening, yaw):
    # The doorway comes from the 3 x 5 block; the missing wall is whichever
    # other side of the final cell reads open once the robot is in it.
    ex, goals, done = _explore_v63(opening)
    assert done and goals[-1].kind == FINAL
    assert ex.final_heading() == pytest.approx(yaw)


def test_final_heading_unknown_until_the_sides_are_mapped():
    ex = Explorer(EP)
    assert ex.final_heading() is None           # no map yet
    ex = Explorer(EP, final_cell_override=(1, 1))
    ex.update_map(render(arena_c()), Transform2D())
    assert ex.final_heading() is None           # no opening on that cell


# A terrain cell behind the curtain (owner, 2026-11-25).

def test_inside_a_terrain_cell_the_next_goal_is_the_way_out():
    # Corridor (0, 0)..(3, 0): curtain between (1, 0) and (2, 0), the cell
    # behind it, (2, 0), taken as terrain. After the push the robot stands
    # in (2, 0): straight on, out to (3, 0).
    ex, goals, pos, done = _explore_doors(
        _curtain_arena(('v', 3, 0)), final_cell_override=(3, 0),
        curtain_sides=frozenset({CURTAIN_SIDE}),
        terrain_cells=frozenset({(2, 0)}))
    assert done
    kinds = [g.kind for g in goals]
    assert kinds.count(CURTAIN) == 1 and kinds.count(TERRAIN) == 1
    push = goals[kinds.index(CURTAIN)]
    out = goals[kinds.index(TERRAIN)]
    assert kinds.index(TERRAIN) == kinds.index(CURTAIN) + 1
    assert _cells_of(push.route) == [(1, 0), (2, 0)]
    assert _cells_of(out.route) == [(2, 0), (3, 0)]
    assert (out.x, out.y) == pytest.approx((2.04, 0.0))
    assert out.yaw == pytest.approx(0.0)
    assert goals[-1].kind == FINAL and goals[-1].cell == (3, 0)
    assert {(0, 0), (1, 0), (2, 0), (3, 0)} <= ex.book.passed


def test_way_out_of_a_terrain_cell_turns_when_straight_on_is_a_wall():
    # Behind the curtain the terrain cell (2, 0) has a wall ahead and is
    # open to the north.
    spec = ArenaSpec(
        cells=frozenset({(0, 0), (1, 0), (2, 0), (2, 1), (2, 2)}),
        opening=('h', 2, 2), interior_walls={('v', 1, 0)})
    ex, goals, pos, done = _explore_doors(
        spec, final_cell_override=(2, 2),
        curtain_sides=frozenset({CURTAIN_SIDE}),
        terrain_cells=frozenset({(2, 0)}))
    assert done
    out = [g for g in goals if g.kind == TERRAIN]
    assert len(out) == 1
    assert _cells_of(out[0].route) == [(2, 0), (2, 1)]
    assert out[0].yaw == pytest.approx(math.pi / 2)
    assert goals[-1].kind == FINAL


def test_dead_end_terrain_cell_is_left_back_through_the_curtain():
    # Nothing open behind the curtain but the curtain itself.
    spec = ArenaSpec(cells=frozenset({(0, 0), (0, 1), (1, 0), (2, 0)}),
                     opening=('h', 0, 1), interior_walls={('v', 1, 0)})
    ex, goals, pos, done = _explore_doors(
        spec, final_cell_override=(0, 1),
        curtain_sides=frozenset({CURTAIN_SIDE}),
        terrain_cells=frozenset({(2, 0)}))
    assert done
    out = [g for g in goals if g.kind == TERRAIN]
    assert len(out) == 1
    assert _cells_of(out[0].route) == [(2, 0), (1, 0)]
    assert out[0].yaw == pytest.approx(math.pi)
    assert goals[-1].kind == FINAL and goals[-1].cell == (0, 1)
    assert [g.kind for g in goals].count(CURTAIN) == 1


def test_can_plan_inside_a_terrain_cell():
    ex = Explorer(EP, terrain_cells=frozenset({(1, 0)}))
    ex.update_map(render(arena_pipe()), Transform2D())
    assert ex.can_plan(1.02, 0.0)
    g = ex.next_goal(1.02, 0.0)
    assert g.kind == TERRAIN and _cells_of(g.route)[0] == (1, 0)


# The start cell (owner, 2026-11-26): the side ahead always open; back, left
# and right prior walls until the map shows them open.

PRIORS = replace(EP, start_prior_sides=((-1, 0), (0, 1), (0, -1)),
                 dead_end_setback_m=0.15)
START_SIDES = {'back': ('v', -1, 0), 'left': ('h', 0, 0),
               'right': ('h', 0, -1), 'ahead': ('v', 0, 0)}


def _front_view(truth, fov_deg=140.0):
    """Return what a scan covering the front fov_deg sees from the start."""
    known = reveal(truth, np.zeros(truth.shape, dtype=bool), 0.0, 0.0)
    rows, cols = np.mgrid[0:truth.shape[0], 0:truth.shape[1]]
    px, py = truth.to_world(rows, cols)
    ahead = np.abs(np.arctan2(py, px)) <= math.radians(fov_deg / 2.0)
    return hide(truth, known & ahead)


def _arena_cell(g):
    return cell_of(g.x, g.y, PITCH)


def test_prior_walls_keep_goals_and_frontiers_out_from_behind_the_start():
    # arena_c: the cells behind (-1, 0) and to the left (0, 1) of the start
    # exist, but the front-only start-up scan has not seen those sides.
    grid = _front_view(render(arena_c()))
    ex = Explorer(PRIORS)
    ex.update_map(grid, Transform2D())
    ex.observe_pose(0.0, 0.0)
    assert ex.prior_walls == {START_SIDES['back'], START_SIDES['left'],
                              START_SIDES['right']}
    assert ex.prior_walls <= set(ex._exclusions())     # painted
    g = ex.next_goal(0.0, 0.0)
    assert g is not None and g.x > 0.3, g
    assert _arena_cell(g) not in {(0, 0), (-1, 0), (0, 1), (0, -1)}
    # Nor through them, nor into the start cell's unseen half, later on.
    candidates = ex._frontier_candidates(
        grid, np.full(grid.shape, 1.0), np.ones(grid.shape, bool),
        tuple(int(v) for v in grid.to_pixel(0.0, 0.0)))
    assert all(x > 0.3 for _, x, _, _ in candidates), candidates


def test_unseen_start_sides_make_a_dead_end_with_the_way_out_ahead():
    # The start in the middle of a 3 x 3 block: none of its other sides has
    # a wall, but none has been seen yet.
    spec = ArenaSpec(cells=rect(3, 3, -1, -1), opening=('v', 1, 0))
    truth = render(spec)
    ex = Explorer(PRIORS)
    ex.update_map(_front_view(truth, 100.0), Transform2D())
    assert ex.model.states[START_SIDES['ahead']] == 'open'
    # A dead end: the goal is set back towards the way out, ahead.
    assert ex.book.goals[(0, 0)] == pytest.approx((0.15, 0.0), abs=0.03)
    assert (0, 0) in ex.observe_pose(0.0, 0.0)
    g = ex.next_goal(0.0, 0.0)
    assert g is not None and g.x > 0.5, g
    # Seen open, each prior wall is dropped for good.
    ex.update_map(truth, Transform2D())
    assert ex.prior_walls == frozenset()
    assert ex.book.goals[(0, 0)] == pytest.approx((0.0, 0.0), abs=0.03)
    ex.update_map(_front_view(truth, 100.0), Transform2D())
    assert ex.prior_walls == frozenset()


@pytest.mark.parametrize('spec_fn', [arena_a, arena_b, arena_c])
def test_open_start_sides_override_their_prior_walls(spec_fn):
    # Arenas a, b and c have cells beside or behind the start: the map shows
    # those sides open, so exploration still covers every cell.
    spec = spec_fn()
    ex, goals, truth, done = _explore(spec, params=PRIORS)
    assert done, f'not finished after {MAX_STEPS} goals'
    assert _truth_cells_with_goal(spec, truth) - ex.book.passed == set()
    assert ex.final_cell == spec.final_cell()
    for g in goals:
        assert _arena_cell(g) in spec.cells, g
    walled = {k for k, s in START_SIDES.items() if s in spec.walls()}
    assert {k for k, s in START_SIDES.items() if s in ex.prior_walls} == \
        walled - {'ahead'}


def test_side_ahead_is_never_closed_as_an_opening():
    # One walled cell open ahead onto open floor: two wall-free positions
    # beyond make the side ahead look like the arena's opening.
    spec = ArenaSpec(cells=frozenset({(0, 0)}), opening=('v', 0, 0))
    plain = Explorer(EP)
    plain.update_map(render(spec), Transform2D())
    plain.observe_pose(0.0, 0.0)
    assert START_SIDES['ahead'] in plain.model.suspected
    g = plain.next_goal(0.0, 0.0)
    assert g is None or g.x < 0.3, g            # shut in
    ex = Explorer(PRIORS)
    ex.update_map(render(spec), Transform2D())
    ex.observe_pose(0.0, 0.0)
    assert START_SIDES['ahead'] not in ex.model.suspected
    g = ex.next_goal(0.0, 0.0)
    assert g is not None and g.x > 0.5, g


def test_competition_start_is_a_dead_end_explored_as_before():
    # arena_v63: the start's back, left and right sides are real walls.
    ex, goals, _, done = _explore(arena_v63(), params=PRIORS)
    plain, plain_goals, _, _ = _explore(arena_v63(),
                                        params=replace(PRIORS,
                                                       start_prior_sides=()))
    assert done
    assert ex.prior_walls == {START_SIDES['back'], START_SIDES['left'],
                              START_SIDES['right']}
    assert [(g.kind, _arena_cell(g)) for g in goals] == \
        [(g.kind, _arena_cell(g)) for g in plain_goals]
    assert _arena_cell(goals[0]) == (1, 0)


def test_first_goal_is_ahead_not_the_blind_spot_behind_the_robot():
    # The robot's height slice covers the front 140 degrees (history
    # 2026-11-24): the start cell's unseen half borders unknown space.
    grid = _front_view(render(arena_v63()), 140.0)
    for params, cell, kind in ((PRIORS, (1, 0), CELL),
                               (EP, (0, 0), FRONTIER)):
        ex = Explorer(params)
        ex.update_map(grid, Transform2D())
        ex.observe_pose(0.0, 0.0)
        g = ex.next_goal(0.0, 0.0)
        assert (g.kind, _arena_cell(g)) == (kind, cell), g
