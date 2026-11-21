#!/usr/bin/env python3
"""
Align a saved SLAM map to the arena cell grid and save it in the arena frame.

Usage:
    python3 map_to_arena.py <map.yaml> <out_prefix> [--pitch 1.02]
        [--start X Y YAW] [--max-yaw-deg 20] [--max-shift 0.3]

The map's frame is taken as the start pose (true for slam_toolbox started
at the start pose), unless --start gives the start pose in the map. The
arena frame is then snapped to the walls with core/arena_frame.py
(refine_arena_frame, as the arena_frame node does with snapping on). The map
is resampled into the arena frame (nearest pixel) and written as
<out_prefix>.pgm/.yaml, with <out_prefix>_check.png showing the walls over
the cell grid. The fake robot can use the result as its world
(FAKE_ROBOT_MAP).
"""

import argparse
import math
import os
import sys

import numpy as np
import yaml

from lite3_mission.core.arena_frame import (
    arena_from_start_pose, refine_arena_frame, RefineParams)

OCC_MIN = 0.65            # map_server convention: occupied above this


def load_map(path: str):
    """Return (occupied mask, unknown mask, resolution, origin x, y)."""
    with open(path) as f:
        meta = yaml.safe_load(f)
    img_path = os.path.join(os.path.dirname(path), meta['image'])
    with open(img_path, 'rb') as f:
        header = f.readline().strip()
        line = f.readline()
        while line.startswith(b'#'):
            line = f.readline()
        w, h = (int(v) for v in line.split())
        maxval = int(f.readline())
        data = np.frombuffer(f.read(w * h), dtype=np.uint8).reshape(h, w)
    if header != b'P5' or maxval != 255:
        raise ValueError('expected a binary 8-bit PGM')
    img = np.flipud(data).astype(float) / 255.0     # row 0 at min y
    occ_p = 1.0 - img if not meta.get('negate', 0) else img
    unknown = np.abs(data[::-1].astype(int) - 205) <= 1
    occ = (occ_p > meta.get('occupied_thresh', OCC_MIN)) & ~unknown
    ox, oy = meta['origin'][0], meta['origin'][1]
    return occ, unknown, float(meta['resolution']), ox, oy


def main() -> int:
    """Align, resample, save."""
    ap = argparse.ArgumentParser()
    ap.add_argument('map')
    ap.add_argument('out')
    ap.add_argument('--pitch', type=float, default=1.02)
    ap.add_argument('--start', type=float, nargs=3, default=(0.0, 0.0, 0.0))
    ap.add_argument('--max-yaw-deg', type=float, default=20.0)
    ap.add_argument('--max-shift', type=float, default=0.3)
    ap.add_argument('--radius', type=float, default=4.0)
    a = ap.parse_args()
    occ, unknown, res, ox, oy = load_map(a.map)
    rows, cols = np.nonzero(occ)
    pts = np.column_stack([ox + (cols + 0.5) * res, oy + (rows + 0.5) * res])
    start = arena_from_start_pose(*a.start)
    params = RefineParams(pitch=a.pitch, radius_m=a.radius,
                          max_yaw_rad=math.radians(a.max_yaw_deg),
                          max_shift_m=a.max_shift, min_points=50)
    map_from_arena, info = refine_arena_frame(pts, start, params, res)
    print('refine:', {k: (round(v, 3) if isinstance(v, float) else v)
                      for k, v in info.items()})
    print(f'map -> arena: x {map_from_arena.x:+.3f} y {map_from_arena.y:+.3f} '
          f'yaw {math.degrees(map_from_arena.yaw):+.2f} deg')

    # Resample into the arena frame over the same extent.
    to_arena = map_from_arena.inverse()
    ax, ay = to_arena.apply(pts[:, 0], pts[:, 1])
    pad = 1.0
    x0, y0 = float(ax.min()) - pad, float(ay.min()) - pad
    w = int(math.ceil((ax.max() + pad - x0) / res))
    h = int(math.ceil((ay.max() + pad - y0) / res))
    r, c = np.mgrid[0:h, 0:w]
    wx, wy = map_from_arena.apply(x0 + (c + 0.5) * res, y0 + (r + 0.5) * res)
    mc = np.floor((wx - ox) / res).astype(int)
    mr = np.floor((wy - oy) / res).astype(int)
    inside = (mr >= 0) & (mr < occ.shape[0]) & (mc >= 0) & (mc < occ.shape[1])
    out_occ = np.zeros((h, w), bool)
    out_unk = np.ones((h, w), bool)
    out_occ[inside] = occ[mr[inside], mc[inside]]
    out_unk[inside] = unknown[mr[inside], mc[inside]]
    pgm = np.where(out_occ, 0, np.where(out_unk, 205, 254)).astype(np.uint8)
    with open(a.out + '.pgm', 'wb') as f:
        f.write(f'P5\n{w} {h}\n255\n'.encode() + np.flipud(pgm).tobytes())
    with open(a.out + '.yaml', 'w') as f:
        f.write(f'image: {os.path.basename(a.out)}.pgm\nresolution: {res}\n'
                f'origin: [{x0}, {y0}, 0.0]\nnegate: 0\n'
                'occupied_thresh: 0.65\nfree_thresh: 0.196\n'
                f'# arena frame; aligned from {os.path.basename(a.map)}: '
                f'map -> arena x {map_from_arena.x:+.3f} '
                f'y {map_from_arena.y:+.3f} '
                f'yaw {math.degrees(map_from_arena.yaw):+.2f} deg\n')

    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, axp = plt.subplots(figsize=(8, 8))
    axp.imshow(pgm, origin='lower', cmap='gray',
               extent=(x0, x0 + w * res, y0, y0 + h * res))
    p = a.pitch
    for i in range(-4, 6):
        axp.axvline((i - 0.5) * p, color='C0', lw=0.5, alpha=0.7)
        axp.axhline((i - 0.5) * p, color='C0', lw=0.5, alpha=0.7)
    axp.plot(0, 0, 'r+', ms=12)
    axp.set_xlim(-2.5, 2.5)
    axp.set_ylim(-1.5, 3.5)
    axp.set_title('aligned map; blue: cell edges; red +: start (0, 0)')
    fig.savefig(a.out + '_check.png', dpi=100)
    print(f'wrote {a.out}.pgm/.yaml and {a.out}_check.png')
    return 0


if __name__ == '__main__':
    sys.exit(main())
