"""Line-of-sight coverage selection (owner's method 2, 2026-11-26)."""
import math, sys
from select_sim import walk_data, Walls, MOUNT, PITCH
from sim import WALKS, score

DIRS = {0: (1, 0), 1: (0, 1), 2: (-1, 0), 3: (0, -1)}
EDGE = {(1, 0): '+x', (-1, 0): '-x', (0, 1): '+y', (0, -1): '-y'}


def ray_cells(walls, cell, d, max_cells, wall_cache):
    """Cells seen down direction d from cell, up to the first wall."""
    out, c = [], cell
    for _ in range(max_cells):
        key = c
        if key not in wall_cache:
            wall_cache[key] = walls.cell_walls(*c)
        if wall_cache[key][EDGE[d]]:
            break                                   # wall on the far side
        c = (c[0] + d[0], c[1] + d[1])
        out.append(c)
        if walls.val(c[0] * PITCH, c[1] * PITCH) < 0:
            break                                   # unknown map
    return out


def select(poses, walls, cams, gap=8.0, align_deg=15, offset_m=0.3,
           max_cells=4, min_new=1):
    covered, keep, last, cache = set(), [], -1e9, {}
    for (t, cam) in sorted(poses):
        if cam not in cams or t - last < gap:
            continue
        x, y, yaw = poses[(t, cam)]
        a = yaw + MOUNT[cam]
        k = round(a / (math.pi / 2)) % 4
        if abs((a - k * math.pi / 2 + math.pi) % (2 * math.pi) - math.pi) > math.radians(align_deg):
            continue
        d = DIRS[k]
        cell = (round(x / PITCH), round(y / PITCH))
        lateral = (y - cell[1] * PITCH) if d[0] else (x - cell[0] * PITCH)
        if abs(lateral) > offset_m:
            continue
        seen = ray_cells(walls, cell, d, max_cells, cache)
        new = [c for c in seen if (c, d) not in covered]
        if len(new) < min_new:
            continue
        covered.update((c, d) for c in seen)
        keep.append((t, cam))
        last = t
    return keep, covered


if __name__ == '__main__':
    for w in WALKS:
        poses, m, truth = walk_data(w)
        walls = Walls(m, truth)
        for cams in (('front', 'left', 'right'), ('left', 'right'), ('front',)):
            for gap in (4.0, 8.0):
                keep, cov = select(poses, walls, cams, gap)
                res = {mf: score(w, keep, mf) for mf in (1, 2)}
                by = {c: sum(1 for _, cc in keep if cc == c) for c in cams}
                print(f'{w} cams {"+".join(cams):16s} gap {gap:g}s: {len(keep):2d} queries {by}; '
                      + '; '.join(f'min_frames {mf}: {r[0]}/{r[1]}/{r[2]} false {r[3]}'
                                  for mf, r in res.items()), flush=True)
