#!/usr/bin/env python3
"""
Batch experiments for navsim.

    python3 run.py --out DIR [--seeds 20] [--jobs 8]

Experiments:
  strategies  nearest / utility / room_first (all other features on)
  ablations   room_first without room turns, without camera coverage,
              without pushing the curtain for points, without detours
  stress      room_first with slower VLM, weaker detection, shorter run
  segmentation  room segmentation methods on partial maps from the runs
Writes results.csv, summary.md and figures to DIR.
"""

import argparse
import csv
import os
import time
from multiprocessing import Pool
from typing import Dict, List, Tuple

import numpy as np

import arena as A
import mission as M
import rooms as R
import world as W

EXPERIMENTS: Dict[str, Dict] = {
    'nearest': dict(strategy='nearest'),
    'utility': dict(strategy='utility'),
    'room_first': dict(strategy='room_first'),
    'rf_no_turns': dict(strategy='room_first', room_turns=False),
    'rf_no_visual': dict(strategy='room_first', visual_coverage=False),
    'rf_no_curtain_pts': dict(strategy='room_first',
                              push_curtain_for_points=False),
    'rf_no_detours': dict(strategy='room_first', detour_budget_s=0.0),
    'rf_600s': dict(strategy='room_first', time_limit_s=600.0),
}
STRESS = {
    'rf_vlm_8s': ('VLM_LATENCY_S', 8.0),
    'rf_detect_0.3': ('DETECT_P', 0.3),
}


DEFAULTS = {attr: getattr(W, attr) for attr, _ in STRESS.values()}


def one(job: Tuple[str, int]) -> Dict:
    name, seed = job
    # Pool workers are reused: restore module constants every job.
    for attr, val in DEFAULTS.items():
        setattr(W, attr, val)
    if name in STRESS:
        attr, val = STRESS[name]
        setattr(W, attr, val)
        params = M.Params(strategy='room_first')
    else:
        params = M.Params(**EXPERIMENTS[name])
    a = A.generate(seed)
    t0 = time.time()
    m = M.Mission(a, params, seed=seed, snapshot_every_s=60.0).run()
    row = m.metrics()
    row.update(experiment=name, seed=seed, wall_s=time.time() - t0)
    # Segmentation on partial maps (snapshots), every method.
    if name == 'room_first':
        seg = {k: [] for k in R.METHODS}
        free = a.grid == A.FREE
        for _, mp, _, _ in m.log.snapshots:
            valid = (mp == 0) & free
            if valid.sum() < 2000:
                continue
            for k, f in R.METHODS.items():
                seg[k].append(R.score(f(mp), a.rooms, valid)['miou'])
        for k, v in seg.items():
            row[f'seg_{k}'] = float(np.nanmean(v)) if v else float('nan')
    return row


def summarise(rows: List[Dict], out: str) -> str:
    keys = ['completed', 'time_s', 'points', 'explored_frac', 'rooms_covered',
            'survivors', 'qr', 'rooms_typed', 'stairs', 'curtains', 'terrain',
            'detours_accepted', 'detour_time_s', 'path_m']
    names = list(EXPERIMENTS) + list(STRESS)
    lines = ['| experiment | n | ' + ' | '.join(keys) + ' |',
             '|' + '---|' * (len(keys) + 2)]
    for n in names:
        rs = [r for r in rows if r['experiment'] == n]
        if not rs:
            continue
        cells = []
        for k in keys:
            v = np.array([float(r[k]) for r in rs])
            cells.append(f'{v.mean():.2f}' if v.mean() < 10 else
                         f'{v.mean():.0f}')
        lines.append(f'| {n} | {len(rs)} | ' + ' | '.join(cells) + ' |')
    seg_rows = [r for r in rows if r['experiment'] == 'room_first']
    lines += ['', '| segmentation method (partial maps) | mean IoU |',
              '|---|---|']
    for k in R.METHODS:
        v = [r[f'seg_{k}'] for r in seg_rows if f'seg_{k}' in r]
        lines.append(f'| {k} | {np.nanmean(v):.3f} |')
    text = '\n'.join(lines)
    with open(os.path.join(out, 'summary.md'), 'w') as f:
        f.write(text + '\n')
    return text


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True)
    ap.add_argument('--seeds', type=int, default=20)
    ap.add_argument('--first-seed', type=int, default=100)
    ap.add_argument('--jobs', type=int, default=8)
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)
    seeds = range(args.first_seed, args.first_seed + args.seeds)
    jobs = [(n, s) for n in list(EXPERIMENTS) + list(STRESS) for s in seeds]
    t0 = time.time()
    with Pool(args.jobs) as pool:
        rows = pool.map(one, jobs, chunksize=1)
    fields = sorted({k for r in rows for k in r})
    with open(os.path.join(args.out, 'results.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        w.writerows(rows)
    print(summarise(rows, args.out))
    print(f'{len(rows)} runs in {time.time() - t0:.0f} s')


if __name__ == '__main__':
    main()
