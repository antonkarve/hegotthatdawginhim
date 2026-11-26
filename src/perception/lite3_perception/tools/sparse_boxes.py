#!/usr/bin/env python3
r"""
Sparse scene boxes: how many box answers a run needs (experiment).

The course server answers far fewer queries than the 1 Hz x 3 cameras the
scene-box rules were tuned on (spec 10.9, 12.5). This keeps only the
frames a slower query rate would have sent, from a scene_boxes.py output
folder (replies.jsonl and the located records of its run step), and
scores the scene cells again with scene_boxes.py score's rules.

Patterns, one query every --deltas s: rr (cameras in turn), front,
sides (left and right in turn), all3 (all three every 3 x delta). Every
start offset on the recorded frame grid is tried, and the spread of the
results is printed: right / wrong / missing scene cells (of the truth's),
and how many offsets gave a cell that is not a scene cell a scene.

Usage (workspace sourced; after scene_boxes.py query and run):
  python3 tools/sparse_boxes.py --out ~/perception_logs/scene_boxes_B \
      --bag bags/walk_cells_B_2026-11-23 \
      --truth docs/perception/truth/walk_cells_B_2026-11-23/truth.yaml \
      [--deltas 4 6 8 12] [--patterns rr front sides all3] \
      [--min-frames 1 2 4]
"""

import argparse
import contextlib
import io
import json
import os
import re
import shutil
import statistics
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import scene_boxes as tool  # noqa: E402

CAMS = ('front', 'left', 'right')


def frames(out: str):
    """[(t, camera)] of every box request; t = image stamp - bag start."""
    with open(os.path.join(out, 'replies.jsonl')) as f:
        rows = [r for r in map(json.loads, f) if r['kind'] == 'box']
    # located.jsonl times count from the image stamps; replies' t from the
    # bag's receive times. Side cameras stamp on receipt, so their median
    # offset is the bag start in stamp time.
    side = [r for r in rows if r['camera'] != 'front'] or rows
    start = statistics.median(r['sec'] + r['nanosec'] * 1e-9 - r['t']
                              for r in side)
    return sorted({(r['sec'] + r['nanosec'] * 1e-9 - start, r['camera'])
                   for r in rows})


def grid_period(allf) -> float:
    """Median spacing of one camera's frames (the sampling period)."""
    gaps = []
    for c in CAMS:
        ts = [t for t, cam in allf if cam == c]
        gaps += [b - a for a, b in zip(ts, ts[1:])]
    return statistics.median(gaps) if gaps else 1.0


def pick(allf, delta: float, pattern: str, phase: float, tol: float):
    """Frames sent at one query every delta s from phase."""
    by = {c: [t for t, cam in allf if cam == c] for c in CAMS}
    end = max(t for t, _ in allf)
    out, k, t = [], 0, phase
    while t <= end:
        if pattern == 'all3':
            cams = CAMS if k % 3 == 0 else ()
        elif pattern == 'rr':
            cams = (CAMS[k % 3],)
        elif pattern == 'front':
            cams = ('front',)
        else:
            cams = (('left', 'right')[k % 2],)
        for c in cams:
            near = min(by[c], key=lambda x: abs(x - t), default=None)
            if near is not None and abs(near - t) <= tol:
                out.append((near, c))
        k += 1
        t += delta
    return out


def score(args, keep, min_frames: int):
    """(right, wrong, missing, false cells text) for the kept frames."""
    tmp = tempfile.mkdtemp(prefix='sparse_')
    try:
        by_cam = {}
        for t, c in keep:
            by_cam.setdefault(c, []).append(t)
        with open(os.path.join(args.out, 'located.jsonl')) as f, \
                open(os.path.join(tmp, 'located.jsonl'), 'w') as out:
            for line in f:
                r = json.loads(line)
                ts = by_cam.get(r['camera'], [])
                if ts and min(abs(r['t'] - t) for t in ts) < 0.05:
                    out.write(line)
        shutil.copy(os.path.join(args.out, 'replies.jsonl'), tmp)
        ns = argparse.Namespace(
            bag=args.bag, truth=args.truth, out=tmp, depth_bias=-1.0,
            boundary_margin=0.0, keep_rejected=False, max_range=0.0,
            min_views=1, view_sep=0.5, min_frames=min_frames,
            unique='greedy')
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            tool.cmd_score(ns)
        text = buf.getvalue()
    finally:
        shutil.rmtree(tmp)
    rwm = re.search(r'  boxes: (\d+) / (\d+) / (\d+)', text)
    false = re.search(r'  boxes: (\{.*\})', text)
    return tuple(int(x) for x in rwm.groups()) + (
        false.group(1) if false else '{}',)


def main() -> int:
    """Run the sweep and print one line per setting."""
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    ap.add_argument('--out', required=True)
    ap.add_argument('--bag', required=True)
    ap.add_argument('--truth', required=True)
    ap.add_argument('--deltas', nargs='+', type=float, default=[4, 6, 8, 12])
    ap.add_argument('--patterns', nargs='+', default=['rr', 'front', 'sides',
                                                      'all3'],
                    choices=('rr', 'front', 'sides', 'all3'))
    ap.add_argument('--min-frames', nargs='+', type=int, default=[1, 2, 4])
    args = ap.parse_args()
    args.out = os.path.expanduser(args.out)
    allf = frames(args.out)
    period = grid_period(allf)
    full = score(args, allf, 4)
    print(f'{args.out}: {len(allf)} frames, grid {period:.1f} s; all frames, '
          f'min_frames 4: right/wrong/missing {full[0]}/{full[1]}/{full[2]},'
          f' false {full[3]}')
    for delta in args.deltas:
        phases = [i * period for i in range(max(1, round(delta / period)))]
        for pattern in args.patterns:
            n = len(pick(allf, delta, pattern, 0.0, period * 0.6))
            if not n:
                continue
            for mf in args.min_frames:
                res = [score(args, pick(allf, delta, pattern, ph,
                                        period * 0.6), mf) for ph in phases]
                right = [r[0] for r in res]
                print(f'every {delta:g} s {pattern:5s} min_frames {mf}: {n} '
                      f'queries; right min/med/max {min(right)}/'
                      f'{statistics.median(right):g}/{max(right)}; wrong max '
                      f'{max(r[1] for r in res)}; offsets with a false cell '
                      f'{sum(r[3] != "{}" for r in res)}/{len(res)}',
                      flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
