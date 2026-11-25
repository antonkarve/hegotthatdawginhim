"""
2.5D world for the simulation: floor heights, walls, ray casting.

Not collected by pytest. A world is a height grid (metres above the start
floor, max surface height per pixel) built from a 2D wall grid (walls get
WALL_HEIGHT_M) plus floor features per cell (terrain, stairs). The fake
robot casts its lidar rays into it (3D point cloud) and stands on it (body
height and tilt from the ground under the footprint).

Heights for the lab arena (owner, 2026-11-20/21; history): walls 0.56 m;
stairs in (0, 2), three steps up from the +i side (0.15 m, then 0.12 m
each) and three down on the -i (open) side; terrain in (1, 0) (slotted)
and (1, 1) (blocks) up to 0.15 m. Step depths and the terrain patterns are
UNVERIFIED approximations.

Not everything in the arena is wall height (owner's photos, 2026-11-25): the
rails of the competition stairs, the curtain, some props and the wooden
sides of the pipe cell stand higher than the walls.
"""

import math
from typing import Callable, Dict, Sequence, Tuple

import numpy as np

from lite3_mission.core.grid import Grid

WALL_HEIGHT_M = 0.56
PITCH = 1.02
OCC = 100

Cell = Tuple[int, int]
HeightFn = Callable[[np.ndarray, np.ndarray], np.ndarray]


def slotted(lx: np.ndarray, ly: np.ndarray) -> np.ndarray:
    """Slotted terrain: 0.10 m ribs 0.10 m wide every 0.25 m along x."""
    return np.where(np.mod(lx + PITCH / 2, 0.25) < 0.10, 0.10, 0.0)


def blocks(lx: np.ndarray, ly: np.ndarray) -> np.ndarray:
    """Block terrain: 0.2 m blocks of 0, 0.05, 0.10, 0.15 m."""
    i = np.floor((lx + PITCH / 2) / 0.2).astype(int)
    j = np.floor((ly + PITCH / 2) / 0.2).astype(int)
    return 0.05 * np.mod(i + 2 * j, 4)


def stairs_minus_x(lx: np.ndarray, ly: np.ndarray) -> np.ndarray:
    """Three steps up from +x (0.15, 0.27, 0.39 m), then three down."""
    edges = [(0.51, 0.31, 0.15), (0.31, 0.11, 0.27), (0.11, -0.09, 0.39),
             (-0.09, -0.29, 0.27), (-0.29, -0.49, 0.15)]
    h = np.zeros_like(lx)
    for hi, lo, height in edges:
        h = np.where((lx <= hi) & (lx > lo), height, h)
    return h


LAB_FLOORS: Dict[Cell, HeightFn] = {
    (1, 0): slotted,
    (1, 1): blocks,
    (0, 2): stairs_minus_x,
}


def stairs_plus_y(lx: np.ndarray, ly: np.ndarray) -> np.ndarray:
    """Return the same stairs turned: up from -y, crossed towards +y."""
    return stairs_minus_x(-ly, lx)


# Stair rails (owner's photos, 2026-11-25): an aluminium A-frame stands along
# each side of the competition stairs, above the wall panels there, about
# twice the height of a wall. Solid here; the real frames are open lattices
# above the panel. Height and clear width between the frames are read off
# the photos: UNVERIFIED.
RAIL_TOP_M = 1.10
RAIL_CLEAR_HALF_M = 0.40


def stairs_plus_y_railed(lx: np.ndarray, ly: np.ndarray) -> np.ndarray:
    """Return stairs_plus_y with a rail along each side."""
    return np.where(np.abs(lx) > RAIL_CLEAR_HALF_M, RAIL_TOP_M,
                    stairs_plus_y(lx, ly))


# arenas.arena_v63: stairs in (4, 1), between (4, 0) and (4, 2).
V63_FLOORS: Dict[Cell, HeightFn] = {(4, 1): stairs_plus_y_railed}


# Rotating-pipe obstacle (owner, 2026-11-24, from photos): a raised wooden
# base filling the cell, a loose plastic pipe across the direction of
# travel between two wooden end blocks, its top about 0.18 m above the base.
# Base height, pipe diameter and length, and the blocks: UNVERIFIED.
PIPE_BASE_M = 0.10
PIPE_TOP_M = 0.18                   # above the base
PIPE_RADIUS_M = 0.075
PIPE_HALF_LENGTH_M = 0.40
PIPE_BLOCK_HALF_M = 0.08            # end blocks, along the travel direction
PIPE_BLOCK_TOP_M = 0.20             # above the base


def pipe_across_x(lx: np.ndarray, ly: np.ndarray) -> np.ndarray:
    """Return the pipe obstacle crossed along x: the pipe lies along y."""
    h = np.full(np.shape(lx), PIPE_BASE_M)
    crown = np.sqrt(np.maximum(PIPE_RADIUS_M ** 2 - lx ** 2, 0.0))
    pipe = (np.abs(lx) <= PIPE_RADIUS_M) & (np.abs(ly) <= PIPE_HALF_LENGTH_M)
    h = np.where(pipe, PIPE_BASE_M + PIPE_TOP_M - PIPE_RADIUS_M + crown, h)
    block = (np.abs(lx) <= PIPE_BLOCK_HALF_M) & \
        (np.abs(ly) > PIPE_HALF_LENGTH_M)
    return np.where(block, PIPE_BASE_M + PIPE_BLOCK_TOP_M, h)


# arenas.arena_pipe: the pipe in (1, 0), crossed from (0, 0) to (2, 0).
PIPE_FLOORS: Dict[Cell, HeightFn] = {(1, 0): pipe_across_x}


def floors_for(mode: str) -> Dict[Cell, HeightFn]:
    """Return the floor features for a FAKE_ROBOT_3D mode."""
    return {'lab': LAB_FLOORS, 'v63': V63_FLOORS,
            'pipe': PIPE_FLOORS}.get(mode, {})


class HeightWorld:
    """Height grid with lookup, ground pose and ray casting."""

    def __init__(self, walls: Grid, floors: Dict[Cell, HeightFn],
                 pitch: float = PITCH, boxes: Sequence = ()) -> None:
        """
        Build heights from a wall grid (OCC pixels) and cell floors.

        boxes (sim_props.Box) are objects standing on flat floor: their
        pixels get the box height (also where the grid marks them occupied)
        and are recorded in box_mask.
        """
        self.res = walls.resolution
        self.ox, self.oy = walls.origin_x, walls.origin_y
        h, w = walls.shape
        rows, cols = np.mgrid[0:h, 0:w]
        x = self.ox + (cols + 0.5) * self.res
        y = self.oy + (rows + 0.5) * self.res
        heights = np.zeros((h, w), dtype=np.float32)
        for (ci, cj), fn in floors.items():
            lx, ly = x - ci * pitch, y - cj * pitch
            inside = (np.abs(lx) <= pitch / 2) & (np.abs(ly) <= pitch / 2)
            heights = np.where(inside, fn(lx, ly), heights)
        heights = np.where(walls.data == OCC, WALL_HEIGHT_M, heights)
        self.box_mask = np.zeros((h, w), bool)
        for b in boxes:
            inside = (np.abs(x - b.cx) <= b.sx / 2) & \
                (np.abs(y - b.cy) <= b.sy / 2)
            heights = np.where(inside, b.sz, heights)
            self.box_mask |= inside
        self.h = heights.astype(np.float32)

    def height(self, x, y) -> np.ndarray:
        """Surface height at points (outside the grid: 0)."""
        c = np.floor((np.asarray(x) - self.ox) / self.res).astype(int)
        r = np.floor((np.asarray(y) - self.oy) / self.res).astype(int)
        ok = (r >= 0) & (r < self.h.shape[0]) & (c >= 0) & \
            (c < self.h.shape[1])
        out = np.zeros(np.shape(c), dtype=np.float32)
        out[ok] = self.h[r[ok], c[ok]]
        return out

    def ground_pose(self, x: float, y: float, yaw: float,
                    half_l: float, half_w: float) -> Tuple[float, float,
                                                           float]:
        """Return (ground z, roll, pitch) from the four foot positions."""
        c, s = math.cos(yaw), math.sin(yaw)
        feet = [(sl * half_l, sw * half_w) for sl in (1, -1)
                for sw in (1, -1)]
        fx = np.array([x + c * u - s * v for u, v in feet])
        fy = np.array([y + s * u + c * v for u, v in feet])
        hz = self.height(fx, fy)                       # FL, FR, RL, RR
        front, rear = (hz[0] + hz[1]) / 2, (hz[2] + hz[3]) / 2
        left, right = (hz[0] + hz[2]) / 2, (hz[1] + hz[3]) / 2
        pitch = math.atan2(rear - front, 2 * half_l)   # nose up negative
        roll = math.atan2(left - right, 2 * half_w)     # left up positive
        return float(hz.mean()), roll, pitch

    def cast(self, origin: np.ndarray, dirs: np.ndarray, max_range: float,
             step: float) -> np.ndarray:
        """
        Range along each unit ray to the first surface (inf if none).

        origin (3,), dirs (n, 3), world frame. Marches in steps of `step`.
        """
        t = np.arange(step, max_range, step, dtype=np.float32)
        out = np.full(len(dirs), np.inf, dtype=np.float32)
        chunk = 2048
        for k in range(0, len(dirs), chunk):
            d = dirs[k:k + chunk].astype(np.float32)
            px = origin[0] + np.outer(d[:, 0], t)
            py = origin[1] + np.outer(d[:, 1], t)
            pz = origin[2] + np.outer(d[:, 2], t)
            hit = pz <= self.height(px, py)
            first = np.where(hit.any(axis=1), hit.argmax(axis=1), -1)
            out[k:k + chunk] = np.where(first >= 0, t[np.maximum(first, 0)],
                                        np.inf)
        return out


def lidar_rays(azimuths: int = 360, elev_min_deg: float = -7.0,
               elev_max_deg: float = 22.0, elev_step_deg: float = 1.0
               ) -> np.ndarray:
    """Return unit rays in the lidar frame (a regular Mid-360 stand-in)."""
    az = np.radians(np.arange(azimuths) * 360.0 / azimuths)
    el = np.radians(np.arange(elev_min_deg, elev_max_deg + 1e-9,
                              elev_step_deg))
    a, e = np.meshgrid(az, el)
    return np.column_stack([(np.cos(e) * np.cos(a)).ravel(),
                            (np.cos(e) * np.sin(a)).ravel(),
                            np.sin(e).ravel()])
