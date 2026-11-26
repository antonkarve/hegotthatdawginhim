"""Coverage selection allowing each (cell, direction) to be seen up to N times."""
import math
from collections import Counter
from select_sim import walk_data, Walls, MOUNT, PITCH
from sim import WALKS, score
from coverage_sim import DIRS, ray_cells


def select(poses, walls, cams, gap, times, align_deg=15, offset_m=0.3,
           max_cells=4, min_sep_s=3.0):
    seen_n, last_line, keep, last, cache = Counter(), {}, [], -1e9, {}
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
        line = (cell, d)
        if t - last_line.get(line, -1e9) < min_sep_s:
            continue                            # same spot: a second view must differ
        seen = ray_cells(walls, cell, d, max_cells, cache)
        if not any(seen_n[(c, d)] < times for c in seen):
            continue
        seen_n.update((c, d) for c in seen)
        last_line[line] = t
        keep.append((t, cam))
        last = t
    return keep


for w in WALKS:
    poses, m, truth = walk_data(w)
    walls = Walls(m, truth)
    for gap in (4.0, 6.0, 8.0):
        keep = select(poses, walls, ('front', 'left', 'right'), gap, 2)
        res = {mf: score(w, keep, mf) for mf in (1, 2)}
        print(f'{w} all cams, each line twice, gap {gap:g}s: {len(keep):2d} queries; '
              + '; '.join(f'min_frames {mf}: {r[0]}/{r[1]}/{r[2]} false {r[3]}' for mf, r in res.items()),
              flush=True)
