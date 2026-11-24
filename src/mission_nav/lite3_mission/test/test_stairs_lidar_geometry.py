"""
Step or wall: the stairs behaviour's lidar check on the lab world geometry.

The lab height world (world3d.py) is seen through the lidar mount, cut to
the height slice (slice.yaml: 0.35-0.50 m, from 0.45 m) and flattened as
pointcloud_to_laserscan does; the ToF sees the same scene. The stairs must
give "step" and a wall "wall" (lite3_locomotion core/stairs.py, P4-D9):
by the lidar slice from 0.55 m, by the ToF alone nearer.
"""

import math

import arenas
from lite3_locomotion.core.stairs import (
    corridor_ahead, lidar_verdict, rise_distance, StairsParams, STEP,
    stepped_profile, tof_verdict, WALL)
from lite3_locomotion.core.tof_geometry import points_level, ToFMount
from lite3_locomotion.core.tof_geometry import zone_rays
import numpy as np
import pytest
import world3d

P = StairsParams()
BASE_H = 0.32
TOF = ToFMount(xyz=(0.30, 0.0, -0.05), pitch=0.70)      # locomotion.yaml
LIDAR_XYZ = np.array([0.187, 0.0, 0.125])
LIDAR_PITCH = math.radians(15.0)
SLICE = (0.35, 0.50, 0.45)          # slice.yaml: min, max height, range_min
BIN = math.radians(0.5)
CORRIDOR = 0.15                     # locomotion.yaml
STAIRS_RISER_X = 0.51               # first riser of (0, 2), seen from +x
WALL_X = 1.53                       # +x wall of (1, 2)
Y = 2.04


def _rot_y(p):
    c, s = math.cos(p), math.sin(p)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def _rot_z(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


@pytest.fixture(scope='module')
def world():
    return world3d.HeightWorld(arenas.render(arenas.arena_lab()),
                               world3d.LAB_FLOORS)


def _verdict(world, x, yaw):
    rz = _rot_z(yaw)
    base = np.array([x, Y, BASE_H])
    rays = world3d.lidar_rays(azimuths=720, elev_max_deg=52.0)
    origin = base + rz @ LIDAR_XYZ
    dirs = rays @ (rz @ _rot_y(LIDAR_PITCH)).T
    r = world.cast(origin, dirs, 12.0, 0.01)
    ok = np.isfinite(r)
    pts = (origin + dirs[ok] * r[ok, None] - np.array([x, Y, 0.0])) @ rz
    rng = np.hypot(pts[:, 0], pts[:, 1])
    keep = (pts[:, 2] >= SLICE[0]) & (pts[:, 2] <= SLICE[1]) & \
        (rng >= SLICE[2])
    bins = np.round(np.arctan2(pts[keep, 1], pts[keep, 0]) / BIN)
    xy = np.array([(rng[keep][bins == b].min() * math.cos(b * BIN),
                    rng[keep][bins == b].min() * math.sin(b * BIN))
                   for b in np.unique(bins)])
    tof_origin = base + rz @ np.array(TOF.xyz)
    tof_dirs = zone_rays(TOF) @ (rz @ _rot_y(TOF.pitch)).T
    tr = world.cast(tof_origin, tof_dirs, 3.5, 0.005)
    tof_pts = points_level(np.where(np.isfinite(tr), tr, np.nan), TOF,
                           0.0, 0.0, BASE_H)
    assert stepped_profile(tof_pts, P)      # the ToF alone sees a rise
    rise = rise_distance(tof_pts, P)
    return (lidar_verdict(rise, corridor_ahead(xy, CORRIDOR), P),
            tof_verdict(tof_pts, rise, P))


@pytest.mark.parametrize('dist', [0.55, 0.65, 0.75, 0.90])
def test_stairs_read_as_a_step(world, dist):
    assert _verdict(world, STAIRS_RISER_X + dist, math.pi)[0] == STEP


@pytest.mark.parametrize('dist', [0.55, 0.65, 0.75, 0.90])
def test_wall_read_as_a_wall(world, dist):
    assert _verdict(world, WALL_X - dist, 0.0)[0] == WALL


# Nearer than the slice can judge (a 1 m cell): the ToF tells them apart.
# (Nearer than about 0.42 m the ToF sees too little floor to call it a rise
# at all, and the crossing ends with "no step ahead".)
@pytest.mark.parametrize('dist', [0.42, 0.46, 0.50])
def test_near_stairs_read_as_a_step_by_the_tof(world, dist):
    assert _verdict(world, STAIRS_RISER_X + dist, math.pi)[1] == STEP


@pytest.mark.parametrize('dist', [0.48, 0.52, 0.55])
def test_near_wall_read_as_a_wall_by_the_tof(world, dist):
    assert _verdict(world, WALL_X - dist, 0.0)[1] == WALL
