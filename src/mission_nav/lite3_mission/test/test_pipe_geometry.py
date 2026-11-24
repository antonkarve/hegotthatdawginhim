"""
What the sensors see of the rotating-pipe obstacle (world3d.PIPE_FLOORS).

The pipe cell of arenas.arena_pipe is seen from the cell before it through
the lidar mount and the height slice (config/slice.yaml), the ToF and the
front depth camera (mounts in gz_world.py). The obstacle's dimensions are
UNVERIFIED (world3d.py), and so is the ToF mount.

- The slice does not show the obstacle while the body is at the height leg
  odometry reports.
- It does once the body is 0.12 m lower than reported, as measured while
  walking in the obstacle gait (2026-11-24: the floor 0.13 to 0.17 m up):
  the pipe then maps as a wall across its cell.
- From the centre of the cell before, the ToF sees the edge of the raised
  base as a rise, not the pipe, which is beyond its view.
- The depth camera sees the pipe from there.
"""

import math
import os

import arenas
import gz_world
from lite3_locomotion.core.stairs import (
    rise_distance, StairsParams, stepped_profile)
from lite3_locomotion.core.tof_geometry import points_level, ToFMount
from lite3_locomotion.core.tof_geometry import zone_rays
import numpy as np
import pytest
import world3d
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
with open(os.path.join(HERE, '..', 'config', 'slice.yaml')) as _f:
    _SLICE = yaml.safe_load(_f)['pointcloud_to_laserscan']['ros__parameters']
PIPE_X = 1.02                       # centre of cell (1, 0)
EDGE_X = 0.51                       # near edge of the raised base
BODY_H = gz_world.BODY_HEIGHT_M
HALF_L, HALF_W = 0.285, 0.195
INTERIOR_M = 0.45                   # inside the cell, clear of its walls


def _rot_y(p):
    c, s = math.cos(p), math.sin(p)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


@pytest.fixture(scope='module')
def world():
    return world3d.HeightWorld(arenas.render(arenas.arena_pipe()),
                               world3d.PIPE_FLOORS)


def _pose(world, x, drop=0.0):
    ground, _, pitch = world.ground_pose(x, 0.0, 0.0, HALF_L, HALF_W)
    return np.array([x, 0.0, ground + BODY_H - drop]), pitch


def _slice_returns_from_the_pipe_cell(world, x, drop):
    """Count slice returns that come from inside the pipe cell."""
    base, pitch = _pose(world, x, drop)
    body = _rot_y(pitch)
    origin = base + body @ np.array(gz_world.LIDAR_XYZ)
    rays = world3d.lidar_rays(azimuths=720, elev_max_deg=52.0)
    dirs = rays @ (body @ _rot_y(gz_world.LIDAR_PITCH_RAD)).T
    r = world.cast(origin, dirs, 8.0, 0.01)
    ok = np.isfinite(r)
    hit = origin + dirs[ok] * r[ok, None]
    # base_footprint as odom_bridge builds it: BODY_H under base_link.
    z = hit[:, 2] - (base[2] - BODY_H)
    rng = np.hypot(hit[:, 0] - x, hit[:, 1])
    keep = (z >= _SLICE['min_height']) & (z <= _SLICE['max_height']) & \
        (rng >= _SLICE['range_min'])
    inside = (np.abs(hit[:, 0] - PIPE_X) < INTERIOR_M) & \
        (np.abs(hit[:, 1]) < INTERIOR_M)
    return int(np.sum(keep & inside))


@pytest.mark.parametrize('x', [-0.2, 0.0, 0.2, 0.4])
def test_slice_does_not_show_the_pipe_at_the_reported_height(world, x):
    assert _slice_returns_from_the_pipe_cell(world, x, 0.0) == 0


@pytest.mark.parametrize('x', [0.0, 0.2])
def test_slice_shows_the_pipe_when_the_body_is_low(world, x):
    assert _slice_returns_from_the_pipe_cell(world, x, 0.12) > 100


def test_tof_sees_the_base_edge_not_the_pipe_from_the_cell_before(world):
    mount = ToFMount(xyz=gz_world.TOF_XYZ, pitch=gz_world.TOF_PITCH_RAD)
    base, pitch = _pose(world, 0.0)
    origin = base + np.array(mount.xyz)
    dirs = zone_rays(mount) @ _rot_y(mount.pitch).T
    r = world.cast(origin, dirs, gz_world.TOF_RANGE_M, 0.005)
    pts = points_level(np.where(np.isfinite(r), r, np.nan), mount, 0.0,
                       pitch, BODY_H)
    params = StairsParams()
    assert stepped_profile(pts, params)
    assert rise_distance(pts, params) == pytest.approx(EDGE_X, abs=0.05)
    seen = pts[~np.isnan(pts).any(axis=1)]
    assert seen[:, 0].max() < PIPE_X - world3d.PIPE_RADIUS_M
    assert seen[:, 2].max() < world3d.PIPE_BASE_M + 0.03


def test_depth_camera_sees_the_pipe_from_the_cell_before(world):
    hfov = gz_world.DEPTH_HFOV_RAD
    vfov = 2 * math.atan(math.tan(hfov / 2) * gz_world.CAMERA_H
                         / gz_world.CAMERA_W)
    az, el = np.meshgrid(np.linspace(-hfov / 2, hfov / 2, 81),
                         np.linspace(-vfov / 2, vfov / 2, 61))
    d = np.column_stack([np.ones(az.size), np.tan(az).ravel(),
                         np.tan(el).ravel()])
    d /= np.linalg.norm(d, axis=1)[:, None]
    base, _ = _pose(world, 0.0)
    origin = base + np.array(gz_world.CAMERA_XYZ)
    dirs = d @ _rot_y(gz_world.CAMERA_PITCH_RAD).T
    r = world.cast(origin, dirs, 6.0, 0.01)
    ok = np.isfinite(r)
    hit = origin + dirs[ok] * r[ok, None]
    on_pipe = (np.abs(hit[:, 0] - PIPE_X) <= world3d.PIPE_RADIUS_M) & \
        (np.abs(hit[:, 1]) <= world3d.PIPE_HALF_LENGTH_M) & \
        (hit[:, 2] > world3d.PIPE_BASE_M + 0.1)
    assert int(on_pipe.sum()) > 200
