"""
Room segmentation of a 2D occupancy map (spec D5, SPEC 7.3 room coverage).

Input is the robot's own map: int8 grid with -1 unknown, 0 free, 100
occupied, as slam_toolbox publishes. Output is a label image (0 = not a
room cell, 1..n = room) over free cells. Four methods:

- morphological: erode free space until it splits, grow the parts back
  (Bormann et al. 2016, ipa_room_segmentation);
- distance: threshold the distance transform at the level that gives the
  most sizeable parts, grow back (same paper);
- door_width: threshold the distance transform at half the widest expected
  doorway, so every door is cut, grow back (uses the arena prior that doors
  are about 0.8-1.0 m wide);
- wall_lines: find long straight wall runs along the map axes and extend
  them across short gaps (doorways) to close rooms, then label the free
  space (the "split along the grid of walls" idea of spec D5).

All growing is a watershed on distance so parts meet in the middle of
doorways. Pure numpy/scipy/OpenCV, no ROS.
"""

from typing import Dict, Tuple

import cv2
import numpy as np
from scipy import ndimage as ndi
from scipy.optimize import linear_sum_assignment

RES = 0.05
ALIGN_SIGN = 1.0   # rotation direction for wall_lines_aligned (checked by test)


def _free(m: np.ndarray) -> np.ndarray:
    return m == 0


def _clean(free: np.ndarray) -> np.ndarray:
    # Close pin-holes in free space (unknown speckle inside rooms).
    return ndi.binary_closing(free, iterations=1) & free | \
        ndi.binary_fill_holes(free) & free


def _grow(seeds: np.ndarray, free: np.ndarray) -> np.ndarray:
    """Grow seed labels over free space along decreasing clearance."""
    if seeds.max() == 0:
        return seeds
    dist = cv2.distanceTransform(free.astype(np.uint8), cv2.DIST_L2, 5)
    cost = (255 - np.clip(dist * 10, 0, 254)).astype(np.uint8)
    markers = seeds.astype(np.int32).copy()
    markers[~free] = -1
    out = ndi.watershed_ift(cost, markers)
    out[~free] = 0
    out[out < 0] = 0
    return out


def _drop_small(labels: np.ndarray, min_cells: int) -> np.ndarray:
    out = np.zeros_like(labels)
    n = 0
    for i, sl in enumerate(ndi.find_objects(labels), start=1):
        if sl is None:
            continue
        part = labels[sl] == i
        if part.sum() >= min_cells:
            n += 1
            out[sl][part] = n
    return out


def morphological(m: np.ndarray, min_room_m2: float = 1.0,
                  max_iter: int = 30) -> np.ndarray:
    """Erode until the free space splits into the most sizeable parts."""
    free = _free(m)
    min_cells = int(min_room_m2 / RES ** 2 / 4)
    best, best_n = None, 0
    cur = free.copy()
    for _ in range(max_iter):
        cur = ndi.binary_erosion(cur, structure=np.ones((3, 3)))
        lab, n = ndi.label(cur)
        lab = _drop_small(lab, min_cells)
        if lab.max() > best_n:
            best, best_n = lab, lab.max()
        if not cur.any():
            break
    if best is None:
        best, _ = ndi.label(free)
    return _grow(best, free)


def distance(m: np.ndarray, min_room_m2: float = 1.0) -> np.ndarray:
    """Threshold the distance transform at the level with most parts."""
    free = _free(m)
    dist = cv2.distanceTransform(free.astype(np.uint8), cv2.DIST_L2, 5) * RES
    min_cells = int(min_room_m2 / RES ** 2 / 4)
    best, best_n = None, 0
    for t in np.arange(0.2, 1.6, 0.05):
        lab, _ = ndi.label(dist > t)
        lab = _drop_small(lab, min_cells)
        if lab.max() > best_n:
            best, best_n = lab, lab.max()
    if best is None:
        best, _ = ndi.label(free)
    return _grow(best, free)


def door_width(m: np.ndarray, door_max_m: float = 1.1,
               min_room_m2: float = 1.0) -> np.ndarray:
    """Cut free space at doorways no wider than door_max_m."""
    free = _free(m)
    dist = cv2.distanceTransform(free.astype(np.uint8), cv2.DIST_L2, 5) * RES
    lab, _ = ndi.label(dist > door_max_m / 2)
    lab = _drop_small(lab, int(min_room_m2 / RES ** 2 / 4))
    return _grow(lab, free)


def _runs(line: np.ndarray):
    """Start/end indices of True runs in a 1D bool array."""
    d = np.diff(np.r_[0, line.astype(np.int8), 0])
    return np.flatnonzero(d == 1), np.flatnonzero(d == -1)


def wall_lines(m: np.ndarray, min_wall_m: float = 0.8,
               max_gap_m: float = 1.2, min_room_m2: float = 1.0,
               band: int = 3) -> np.ndarray:
    """Close doorway gaps along axis-aligned wall lines, label free space."""
    occ = m == 100
    free = _free(m)
    closed = occ.copy()
    min_run = int(min_wall_m / RES)
    max_gap = int(max_gap_m / RES)
    for axis in (0, 1):
        o = occ if axis == 0 else occ.T
        c = closed if axis == 0 else closed.T
        for r in range(o.shape[0]):
            # A wall line: occupied in a thin band around this row.
            row = o[max(r - band // 2, 0):r + band // 2 + 1].any(axis=0) \
                if band > 1 else o[r]
            starts, ends = _runs(row)
            long_run = (ends - starts) >= min_run
            # Close a gap if at least one side is a long wall run; the other
            # side may be a short stub or a crossing wall (door at a corner).
            for i in range(len(starts) - 1):
                gap = starts[i + 1] - ends[i]
                if 0 < gap <= max_gap and (long_run[i] or long_run[i + 1]):
                    c[r, ends[i]:starts[i + 1]] = True
    sep = closed & ~occ
    rooms_free = free & ~ndi.binary_dilation(sep, iterations=1)
    lab, _ = ndi.label(rooms_free)
    lab = _drop_small(lab, int(min_room_m2 / RES ** 2))
    return _grow(lab, free)


def dominant_angle(m: np.ndarray) -> float:
    """Dominant wall direction modulo 90 degrees, in radians [-pi/4, pi/4).

    The map frame follows the robot's start heading, so the arena's wall
    grid is generally rotated in the map. Uses a gradient-orientation
    histogram of the occupied cells, folded to 90 degrees.
    """
    occ = (m == 100).astype(np.float32)
    gx = cv2.Sobel(occ, cv2.CV_32F, 1, 0, ksize=3)
    gy = cv2.Sobel(occ, cv2.CV_32F, 0, 1, ksize=3)
    mag = np.hypot(gx, gy)
    sel = mag > 0.5
    if sel.sum() < 50:
        return 0.0
    ang = np.arctan2(gy[sel], gx[sel])
    # Fold to 90 degrees with the 4x angle trick, weighted by magnitude.
    c = np.sum(mag[sel] * np.cos(4 * ang))
    s = np.sum(mag[sel] * np.sin(4 * ang))
    return float(np.arctan2(s, c) / 4)


def _rotate(img: np.ndarray, angle: float, shape=None,
            fill=0) -> np.ndarray:
    h, w = img.shape
    deg = np.degrees(angle)
    if shape is None:
        diag = int(np.ceil(np.hypot(h, w)))
        shape = (diag, diag)
    M = cv2.getRotationMatrix2D((w / 2, h / 2), deg, 1.0)
    M[0, 2] += shape[1] / 2 - w / 2
    M[1, 2] += shape[0] / 2 - h / 2
    return cv2.warpAffine(img, M, (shape[1], shape[0]),
                          flags=cv2.INTER_NEAREST,
                          borderMode=cv2.BORDER_CONSTANT, borderValue=fill)


def _unrotate(img: np.ndarray, angle: float, shape) -> np.ndarray:
    H, W = img.shape
    h, w = shape
    M = cv2.getRotationMatrix2D((w / 2, h / 2), np.degrees(angle), 1.0)
    M[0, 2] += W / 2 - w / 2
    M[1, 2] += H / 2 - h / 2
    return cv2.warpAffine(img, M, (w, h),
                          flags=cv2.INTER_NEAREST | cv2.WARP_INVERSE_MAP,
                          borderMode=cv2.BORDER_CONSTANT, borderValue=0)


def wall_lines_aligned(m: np.ndarray, **kw) -> np.ndarray:
    """wall_lines after rotating the map so the walls are axis-aligned."""
    a = dominant_angle(m)
    if abs(a) < np.radians(1.0):
        return wall_lines(m, **kw)
    # Shift values by +1 so unknown (-1) survives the uint8 warp; padding
    # becomes 0 there, i.e. unknown after shifting back.
    shifted = (m.astype(np.int16) + 1).astype(np.uint8)
    mr = (_rotate(shifted, ALIGN_SIGN * a).astype(np.int16) - 1).astype(np.int8)
    lab = wall_lines(mr, **kw)
    out = _unrotate(lab.astype(np.float32), ALIGN_SIGN * a,
                    m.shape).astype(np.int32)
    out[m != 0] = 0
    return out


def enclosure(m: np.ndarray, reach_m: float = 1.0, n_dirs: int = 16) -> np.ndarray:
    """Share of n_dirs rays from each cell that hit a wall within reach_m."""
    occ = m == 100
    h, w = occ.shape
    hits = np.zeros((h, w), np.float32)
    steps = int(reach_m / RES)
    for k in range(n_dirs):
        a = 2 * np.pi * k / n_dirs
        hit = np.zeros((h, w), bool)
        for i in range(1, steps + 1):
            dr, dc = int(round(i * np.sin(a))), int(round(i * np.cos(a)))
            sh = np.zeros_like(occ)
            rs = slice(max(dr, 0), h + min(dr, 0))
            rd = slice(max(-dr, 0), h + min(-dr, 0))
            cs = slice(max(dc, 0), w + min(dc, 0))
            cd = slice(max(-dc, 0), w + min(-dc, 0))
            sh[rd, cd] = occ[rs, cs]
            hit |= sh
        hits += hit
    return hits / n_dirs


def pockets(m: np.ndarray, min_enclosed: float = 0.8, reach_m: float = 1.0,
            min_room_m2: float = 0.1, max_room_m2: float = 1.5) -> np.ndarray:
    """Small rooms (booths) as compact regions of highly enclosed free space."""
    free = _free(m)
    enc = enclosure(m, reach_m)
    core = free & (enc >= min_enclosed)
    lab, _ = ndi.label(core)
    out = np.zeros_like(lab)
    n = 0
    for i, sl in enumerate(ndi.find_objects(lab), start=1):
        part = lab[sl] == i
        area = part.sum() * RES ** 2
        if min_room_m2 <= area <= max_room_m2:
            n += 1
            out[sl][part] = n
    return out


def _fold_score(c: float, sums: np.ndarray) -> float:
    pos = (np.arange(len(sums)) + 0.5) * RES
    h, _ = np.histogram(pos % c, bins=int(round(c / RES)), range=(0, c),
                        weights=sums)
    k = int(np.argmax(h))
    return (h[k] + h[k - 1] + h[(k + 1) % len(h)]) / max(sums.sum(), 1.0)


def _pitches(pitch_range, colsum, rowsum):
    """Coarse pitch grid plus a fine search around the best coarse ones."""
    coarse = np.arange(pitch_range[0], pitch_range[1], 0.005)
    sc = [_fold_score(c, colsum) + _fold_score(c, rowsum) for c in coarse]
    top = max(sc)
    out = list(coarse)
    for c, v in zip(coarse, sc):
        if v >= 0.97 * top:
            out += list(np.arange(c - 0.005, c + 0.005, 0.0005))
    return sorted(set(np.round(out, 5)))


def lattice(m: np.ndarray, pitch_range=(0.6, 1.05)):
    """Estimate a grid course's cell pitch and offsets from wall cells.

    Walls lie on lines x = ox + k c and y = oy + k c. The pitch c maximises
    how sharply the wall cells' coordinates fold onto one phase. Returns
    (c, ox, oy) in metres, or None. Assumes the map is axis-aligned with the
    grid (rotate with dominant_angle first otherwise).
    """
    occ = m == 100
    if occ.sum() < 100:
        return None
    # Long wall lines dominate column / row sums; furniture edges do not.
    colsum = occ.sum(axis=0).astype(float)
    rowsum = occ.sum(axis=1).astype(float)
    cand = []
    for c in _pitches(pitch_range, colsum, rowsum):
        score, phase = 0.0, []
        for sums in (colsum, rowsum):
            pos = (np.arange(len(sums)) + 0.5) * RES
            h, e = np.histogram(pos % c, bins=int(round(c / RES)),
                                range=(0, c), weights=sums)
            k = int(np.argmax(h))
            score += (h[k] + h[k - 1] + h[(k + 1) % len(h)]) / sums.sum()
            phase.append(e[k] + RES / 2)
        cand.append((score, c, phase[0], phase[1]))
    top = max(sc for sc, _, _, _ in cand)
    # Walls also fold onto fractions of the true pitch: of the near-best
    # candidates take the largest pitch.
    good = sorted((x for x in cand if x[0] >= 0.97 * top), key=lambda x: x[1])
    # Group near-best pitches that lie within 2 cm of each other; take the
    # group with the largest pitch, then the best score inside it.
    groups, cur = [], [good[0]]
    for x in good[1:]:
        if x[1] - cur[-1][1] <= 0.02:
            cur.append(x)
        else:
            groups.append(cur)
            cur = [x]
    groups.append(cur)
    _, c, ox, oy = max(groups[-1], key=lambda x: x[0])
    return c, ox, oy


def grid_cells(m: np.ndarray, **kw) -> np.ndarray:
    """Label free cells by the estimated grid cell they fall in."""
    est = lattice(m)
    out = np.zeros(m.shape, np.int32)
    if est is None:
        return out
    c, ox, oy = est
    h, w = m.shape
    ys, xs = np.mgrid[0:h, 0:w]
    ci = np.floor(((xs + 0.5) * RES - ox) / c).astype(int)
    cj = np.floor(((ys + 0.5) * RES - oy) / c).astype(int)
    ncol = ci.max() + 2
    lab = (cj + 1) * ncol + (ci + 1) + 1
    out = np.where(m == 0, lab, 0)
    return out


METHODS = {
    'pockets': pockets,
    'grid_cells': grid_cells,
    'morphological': morphological,
    'distance': distance,
    'door_width': door_width,
    'wall_lines': wall_lines,
    'wall_lines_aligned': wall_lines_aligned,
}


def score(pred: np.ndarray, truth: np.ndarray,
          valid: np.ndarray) -> Dict[str, float]:
    """Match predicted rooms to true rooms on valid cells (Hungarian on IoU).

    truth uses -1 for no room. Returns mean IoU over true rooms, counts of
    predicted and true rooms, and over/under-segmentation counts.
    """
    p = np.where(valid, pred, 0)
    t = np.where(valid, truth, -1)
    tids = [i for i in np.unique(t) if i >= 0 and (t == i).sum() > 100]
    pids = [i for i in np.unique(p) if i > 0]
    if not tids:
        return {'miou': float('nan'), 'n_true': 0, 'n_pred': len(pids),
                'over': 0, 'under': 0}
    iou = np.zeros((len(tids), max(len(pids), 1)))
    inter_m = np.zeros_like(iou)
    for a, ti in enumerate(tids):
        tm = t == ti
        for b, pi in enumerate(pids):
            pm = p == pi
            inter = np.logical_and(tm, pm).sum()
            if inter:
                iou[a, b] = inter / np.logical_or(tm, pm).sum()
                inter_m[a, b] = inter / tm.sum()
    rows, cols = linear_sum_assignment(-iou)
    miou = float(iou[rows, cols].sum() / len(tids))
    # A true room split into several predictions with >20 % share each.
    over = int(sum((inter_m[a] > 0.2).sum() > 1 for a in range(len(tids))))
    # A prediction covering >20 % of several true rooms.
    under = 0
    for b in range(len(pids)):
        shares = [np.logical_and(t == ti, p == pids[b]).sum() / (t == ti).sum()
                  for ti in tids]
        under += int(sum(s > 0.2 for s in shares) > 1)
    return {'miou': miou, 'n_true': len(tids), 'n_pred': len(pids),
            'over': over, 'under': under}


def room_of(labels: np.ndarray, x: float, y: float) -> int:
    """Label at a position in metres (0 if none)."""
    r, c = int(y / RES), int(x / RES)
    if 0 <= r < labels.shape[0] and 0 <= c < labels.shape[1]:
        return int(labels[r, c])
    return 0


def centroid(labels: np.ndarray, rid: int) -> Tuple[float, float]:
    """Centre of a room in metres."""
    rr, cc = np.nonzero(labels == rid)
    return (cc.mean() + 0.5) * RES, (rr.mean() + 0.5) * RES
