"""
Props for the simulation: wall prints and floor objects (not collected).

A props file (test/props/*.yaml) lists:
- prints: flat sheets on a cell's wall (survivors, QR codes, hazard signs),
  given by cell, wall side (+x, -x, +y, -y as seen from the cell centre),
  offset along the wall (m, positive to the viewer's right when facing the
  wall), centre height, size [width, height] and texture. The sheet is put
  on the wall face found by ray casting the height world at that height, so
  it lands on the walls of any world, including real maps.
- objects: boxes on the floor (toy objects), given by cell, offset [dx, dy]
  from the cell centre, size [sx, sy, sz] and texture, on flat floor. They are added to
  the occupancy grid (collisions, 2D scan) and the height world (3D cloud,
  ToF) as well as rendered in Gazebo.
"""

import math
import os
from dataclasses import dataclass
from typing import List, Sequence, Tuple

import numpy as np
import yaml

OCC = 100
SIDES = {'+x': (1.0, 0.0), '-x': (-1.0, 0.0), '+y': (0.0, 1.0),
         '-y': (0.0, -1.0)}
SHEET_THICKNESS_M = 0.002
SHEET_GAP_M = 0.004               # from the wall face, against z-fighting
WALL_SEARCH_M = 0.9
WALL_SLACK_M = 0.25                # wall face at least this near the line


@dataclass(frozen=True)
class Print:
    """A sheet on a wall."""

    name: str
    cell: Tuple[int, int]
    side: str
    offset: float
    z: float
    size: Tuple[float, float]
    texture: str


@dataclass(frozen=True)
class Box:
    """A box on the floor, arena frame."""

    name: str
    cx: float
    cy: float
    sx: float
    sy: float
    sz: float
    texture: str


@dataclass(frozen=True)
class Props:
    """Everything in a props file."""

    prints: Tuple[Print, ...]
    boxes: Tuple[Box, ...]


def load(path: str, pitch: float = 1.02) -> Props:
    """Read a props file; textures are relative to the file."""
    with open(path) as f:
        data = yaml.safe_load(f) or {}
    base = os.path.dirname(os.path.abspath(path))
    prints = tuple(
        Print(p['name'], tuple(p['cell']), p['side'],
              float(p.get('offset', 0.0)), float(p['z']),
              tuple(float(v) for v in p['size']),
              os.path.join(base, p['texture']))
        for p in data.get('prints', []))
    for p in prints:
        if p.side not in SIDES:
            raise ValueError(f'{p.name}: side must be one of {list(SIDES)}')
    boxes = tuple(
        Box(o['name'], o['cell'][0] * pitch + o['offset'][0],
            o['cell'][1] * pitch + o['offset'][1],
            *(float(v) for v in o['size']), os.path.join(base, o['texture']))
        for o in data.get('objects', []))
    return Props(prints, boxes)


def box_mask(shape: Tuple[int, int], res: float, ox: float, oy: float,
             boxes: Sequence[Box]) -> Tuple[np.ndarray, np.ndarray]:
    """Return (mask of pixels under any box, box height per pixel)."""
    rows, cols = np.mgrid[0:shape[0], 0:shape[1]]
    x = ox + (cols + 0.5) * res
    y = oy + (rows + 0.5) * res
    mask = np.zeros(shape, bool)
    height = np.zeros(shape, np.float32)
    for b in boxes:
        inside = (np.abs(x - b.cx) <= b.sx / 2) & (np.abs(y - b.cy) <= b.sy / 2)
        mask |= inside
        height = np.where(inside, np.maximum(height, b.sz), height)
    return mask, height


def mark_objects(grid, boxes: Sequence[Box]) -> None:
    """Mark the boxes occupied in a world grid (in place)."""
    mask, _ = box_mask(grid.shape, grid.resolution, grid.origin_x,
                       grid.origin_y, boxes)
    grid.data[mask] = OCC


@dataclass(frozen=True)
class PlacedPrint:
    """A print with its pose: centre on the wall, facing yaw."""

    spec: Print
    x: float
    y: float
    z: float
    yaw: float


def place_prints(world, prints: Sequence[Print],
                 pitch: float = 1.02) -> List[PlacedPrint]:
    """Find each print's wall face by casting from its cell centre."""
    out = []
    for p in prints:
        dx, dy = SIDES[p.side]
        # Viewer facing the wall (direction (dx, dy)): right is (dy, -dx).
        rx, ry = dy, -dx
        cx = p.cell[0] * pitch + rx * p.offset
        cy = p.cell[1] * pitch + ry * p.offset
        # Nearest wall point over the sheet (real-map walls are uneven),
        # so no part of the sheet ends up inside the wall.
        w, h = p.size
        rs = []
        for a in np.linspace(-w / 2, w / 2, 5):
            for b in np.linspace(-h / 2, h / 2, 3):
                origin = np.array([cx + rx * a, cy + ry * a, p.z + b])
                rs.append(float(world.cast(origin, np.array([[dx, dy, 0.0]]),
                                           WALL_SEARCH_M, 0.005)[0]))
        # Hits well short of the nominal wall line are props in the room
        # (real maps), not the wall.
        rs = [v for v in rs if v >= pitch / 2 - WALL_SLACK_M]
        r = min(rs) if rs else math.inf
        if not math.isfinite(r):
            raise ValueError(f'{p.name}: no wall within {WALL_SEARCH_M} m '
                             f'on side {p.side} of cell {p.cell}')
        d = r - SHEET_GAP_M - SHEET_THICKNESS_M / 2
        out.append(PlacedPrint(p, cx + dx * d, cy + dy * d, p.z,
                               math.atan2(-dy, -dx)))
    return out


def _material(texture: str) -> str:
    return f"""<material>
          <ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse>
          <pbr><metal><albedo_map>file://{texture}</albedo_map>
            <metalness>0</metalness><roughness>1</roughness></metal></pbr>
        </material>"""


def sdf(placed: Sequence[PlacedPrint], boxes: Sequence[Box]) -> str:
    """Return SDF models for the prints and boxes (on flat floor)."""
    parts = []
    for pp in placed:
        w, h = pp.spec.size
        parts.append(f"""
  <model name="print_{pp.spec.name}">
    <static>true</static>
    <pose>{pp.x} {pp.y} {pp.z} 0 0 {pp.yaw}</pose>
    <link name="link">
      <visual name="v">
        <geometry><box><size>{SHEET_THICKNESS_M} {w} {h}</size></box>
        </geometry>
        {_material(pp.spec.texture)}
      </visual>
    </link>
  </model>""")
    for b in boxes:
        z = b.sz / 2
        parts.append(f"""
  <model name="object_{b.name}">
    <static>true</static>
    <pose>{b.cx} {b.cy} {z} 0 0 0</pose>
    <link name="link">
      <visual name="v">
        <geometry><box><size>{b.sx} {b.sy} {b.sz}</size></box></geometry>
        {_material(b.texture)}
      </visual>
    </link>
  </model>""")
    return ''.join(parts)
