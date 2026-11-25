"""
Step or wall from the line-up point: the stairs behaviour's lidar check.

The competition-shaped height world (world3d.V63_FLOORS: stairs in (4, 1),
first riser at the cell side) is seen through the lidar mount, cut to the
height slice (config/slice.yaml) and flattened as pointcloud_to_laserscan
does. From the line-up point, the centre of the cell before, the stairs
must read "no wall" and a wall at a cell side "wall"
(lite3_locomotion core/stairs.py lidar_wall_ahead, with the limits of
locomotion.yaml; P4-D14). The robot has no ToF sensor (owner, 2026-11-25):
the slice is the only step-or-wall check.
"""

import math
import os

import arenas
import gz_world
from lite3_locomotion.core.stairs import (
    corridor_ahead, lidar_wall_ahead, rail_offset, RailWindow)
import numpy as np
import pytest
import world3d
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))


def _params(*parts):
    with open(os.path.join(HERE, '..', *parts)) as f:
        return yaml.safe_load(f)


SLICE = _params('config', 'slice.yaml')[
    'pointcloud_to_laserscan']['ros__parameters']
STAIRS = _params('..', 'lite3_locomotion', 'config', 'locomotion.yaml')[
    'stairs_behaviour']['ros__parameters']
PITCH = 1.02
BIN = math.radians(0.5)
LINEUP = (4 * PITCH, 0.0)           # centre of (4, 0), before the stairs
TO_STAIRS = math.pi / 2             # the stairs cell (4, 1) lies towards +y
TO_WALL = -math.pi / 2              # the outer wall of (4, 0) towards -y


def _rot_y(p):
    c, s = math.cos(p), math.sin(p)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def _rot_z(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


@pytest.fixture(scope='module')
def world():
    return world3d.HeightWorld(arenas.render(arenas.arena_v63()),
                               world3d.V63_FLOORS)


def _scan_xy(world, yaw, forward=0.0, body_drop=0.0, side=0.0):
    """
    Return the slice's points from the line-up point, facing yaw.

    forward and side (to the left of yaw) move the robot off that point.
    """
    x = LINEUP[0] + forward * math.cos(yaw) - side * math.sin(yaw)
    y = LINEUP[1] + forward * math.sin(yaw) + side * math.cos(yaw)
    rz = _rot_z(yaw)
    base = np.array([x, y, gz_world.BODY_HEIGHT_M - body_drop])
    rays = world3d.lidar_rays(azimuths=720, elev_max_deg=52.0)
    origin = base + rz @ np.array(gz_world.LIDAR_XYZ)
    dirs = rays @ (rz @ _rot_y(gz_world.LIDAR_PITCH_RAD)).T
    r = world.cast(origin, dirs, 12.0, 0.01)
    ok = np.isfinite(r)
    # base_footprint as odom_bridge builds it: the reported body height
    # under base_link, whatever the body's true height.
    pts = (origin + dirs[ok] * r[ok, None]
           - np.array([x, y, -body_drop])) @ rz
    rng = np.hypot(pts[:, 0], pts[:, 1])
    keep = (pts[:, 2] >= SLICE['min_height']) & \
        (pts[:, 2] <= SLICE['max_height']) & (rng >= SLICE['range_min'])
    bins = np.round(np.arctan2(pts[keep, 1], pts[keep, 0]) / BIN)
    return np.array([(rng[keep][bins == b].min() * math.cos(b * BIN),
                      rng[keep][bins == b].min() * math.sin(b * BIN))
                     for b in np.unique(bins)]).reshape(-1, 2)


def _ahead(world, yaw, forward=0.0, body_drop=0.0, side=0.0):
    """Return the corridor returns of _scan_xy."""
    return corridor_ahead(_scan_xy(world, yaw, forward, body_drop, side),
                          STAIRS['scan_corridor_half_width_m'])


RAILS = RailWindow(
    STAIRS['rail_forward_min_m'], STAIRS['rail_forward_max_m'],
    STAIRS['rail_side_min_m'], STAIRS['rail_side_max_m'],
    STAIRS['rail_min_hits'], STAIRS['rail_side_percentile'],
    STAIRS['rail_width_min_m'], STAIRS['rail_width_max_m'])


def _wall(ahead):
    return lidar_wall_ahead(ahead, STAIRS['notof_wall_max_m'],
                            STAIRS['scan_wall_min_hits'])


def test_first_riser_is_at_the_cell_side_in_this_world(world):
    # What notof_wall_max_m assumes (UNVERIFIED on the real stairs). The
    # height grid has 0.05 m pixels: within one pixel of the side at 0.51 m.
    x = LINEUP[0]
    assert world.height(x, 0.46) == 0.0
    assert world.height(x, 0.56) == pytest.approx(0.15)


@pytest.mark.parametrize('forward', [-0.03, 0.0, 0.03])
def test_stairs_read_as_no_wall(world, forward):
    # The slice passes over the first two risers (0.15 and 0.27 m): the
    # nearest return is the third, two treads on.
    ahead = _ahead(world, TO_STAIRS, forward)
    assert not _wall(ahead)
    assert ahead.min() > STAIRS['notof_wall_max_m'] + 0.15


@pytest.mark.parametrize('side, turned', [(0.13, 0.0), (-0.13, 0.0),
                                          (0.13, -0.1), (-0.13, 0.1)])
def test_the_rails_are_not_taken_for_a_wall(world, side, turned):
    # The rails beside the stairs (world3d, owner's photos 2026-11-25) are
    # in the slice from the floor. 0.13 m to the side (the offset seen in
    # the simulated runs of 2026-11-25) and turned 0.1 rad towards the
    # nearer rail (three times the squaring tolerance): still outside the
    # corridor judged.
    assert not _wall(_ahead(world, TO_STAIRS + turned, side=side))


@pytest.mark.parametrize('side', [-0.16, -0.05, 0.0, 0.05, 0.16])
@pytest.mark.parametrize('body_drop', [0.0, 0.12])
def test_the_offset_between_the_rails_is_measured(world, side, body_drop):
    # What the centring before the stairs sidesteps by. The stairs cell's
    # middle is the crossing line here; the height grid has 0.05 m pixels.
    # With the body 0.12 m lower than reported the second riser is in the
    # slice between the rails and must not change the answer.
    # The robot stands notof_lineup_back_m behind the line-up point.
    off = rail_offset(_scan_xy(world, TO_STAIRS, body_drop=body_drop,
                               forward=-STAIRS['notof_lineup_back_m'],
                               side=side), RAILS)
    assert off == pytest.approx(side, abs=0.04)


def test_no_rails_towards_a_wall(world):
    # Nothing lies beyond a wall at the cell side. (A cell walled on both
    # sides does read as a pair of sides, 1.02 m apart: the stairs' own
    # wall panels are meant to count where there are no rails.)
    assert rail_offset(_scan_xy(world, TO_WALL), RAILS) is None


def test_a_rail_straight_ahead_is_refused(world):
    # 0.35 m to the side the robot faces a rail: read as a wall, refused.
    assert _wall(_ahead(world, TO_STAIRS, side=0.35))


def test_stairs_read_as_no_wall_with_the_body_lower_than_reported(world):
    # 0.12 m low (as measured walking in the obstacle gait, 2026-11-24):
    # the second riser shows, still beyond the limit.
    assert not _wall(_ahead(world, TO_STAIRS, body_drop=0.12))


def test_stairs_are_refused_when_the_body_is_far_too_low(world):
    # 0.22 m low (crouched): the first riser is in the slice and reads as
    # a wall. The crossing is refused: the safe side.
    assert _wall(_ahead(world, TO_STAIRS, body_drop=0.22))


@pytest.mark.parametrize('forward', [-0.05, -0.03, 0.0])
def test_wall_at_the_cell_side_reads_as_a_wall(world, forward):
    assert _wall(_ahead(world, TO_WALL, forward))


def test_wall_is_not_seen_from_too_near(world):
    # The blind spot (history 2026-11-25): the slice drops returns nearer
    # than range_min, and a wall at the cell side is only a few centimetres
    # beyond it. 6 cm too near, nothing is left ahead and the check cannot
    # refuse. Owner decision, 2026-11-25: the stairs hint is trusted.
    ahead = _ahead(world, TO_WALL, 0.06)
    assert len(ahead) == 0
    assert not _wall(ahead)
