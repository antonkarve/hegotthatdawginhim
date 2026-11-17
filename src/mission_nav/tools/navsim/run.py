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
# Booths under 1 m x 1 m: inspected from the doorway, never entered.
SMALL_BASE = dict(seg_method='pockets', seg_kw=dict(min_enclosed=0.75),
                  room_turns=False)
SMALL_EXPERIMENTS: Dict[str, Dict] = {
    'nearest': dict(strategy='nearest'),
    'utility': dict(strategy='utility'),
    'room_first': dict(strategy='room_first'),
    'rf_no_inspect': dict(strategy='room_first', inspect_rooms=False),
    'rf_no_visual': dict(strategy='room_first', visual_coverage=False),
    'rf_lidar_only': dict(strategy='room_first', inspect_rooms=False,
                          visual_coverage=False),
    'rf_seg_wall_lines': dict(strategy='room_first', seg_method='wall_lines',
                              seg_kw=dict(max_gap_m=0.65, min_wall_m=0.15,
                                          min_room_m2=0.2)),
    'rf_no_curtain_pts': dict(strategy='room_first',
                              push_curtain_for_points=False),
    'rf_no_detours': dict(strategy='room_first', detour_budget_s=0.0),
}
# Grid course of cells under 1 m that the robot walks (owner feedback):
# narrow passages, printed images on walls, toy furniture in dead-end rooms.
CELLS_BASE = dict(strategy='nearest', seg_method='pockets',
                  seg_kw=dict(min_enclosed=0.75), room_turns=False,
                  inspect_rooms=False, planner_radius_m=0.22,
                  planner_cell_m=0.05, curtain_lineup_m=0.42,
                  visual_min_cells=10, visual_target='cells', cells_near_m=0.0,
                  _world=dict(COVER_RANGE_M=2.0, PRINT_RANGE_M=2.0))
SIDE_ROLLING = [(o, f, r, False) for o, f, r, _ in W.CAMERAS]
CELLS_EXPERIMENTS: Dict[str, Dict] = {
    'baseline': dict(),
    'front_camera_only': dict(_world=dict(COVER_RANGE_M=2.0, PRINT_RANGE_M=2.0,
                                          CAMERAS=W.FRONT_ONLY)),
    'side_rolling_shutter': dict(_world=dict(COVER_RANGE_M=2.0,
                                             PRINT_RANGE_M=2.0,
                                             CAMERAS=SIDE_ROLLING)),
    'no_tof': dict(tof_enabled=False),
    'no_tof_no_side': dict(tof_enabled=False,
                           _world=dict(COVER_RANGE_M=2.0, PRINT_RANGE_M=2.0,
                                       CAMERAS=W.FRONT_ONLY)),
    'cells_cover_interleaved': dict(cells_near_m=1.5),
    'lidar_only': dict(visual_coverage=False),
    'visit_all_cells': dict(cell_cover_frac=1.01, time_limit_s=1500.0),
    'no_curtain_pts': dict(push_curtain_for_points=False),
    'print_range_1.2': dict(_world=dict(COVER_RANGE_M=1.2, PRINT_RANGE_M=1.2)),
    'detect_0.3': dict(_world=dict(COVER_RANGE_M=2.0, PRINT_RANGE_M=2.0,
                                   DETECT_P=0.3)),
}
# Booklet v5.1 (2026-11-17): 1.02 m cells, 4 terrain cells, about 360 s
# per run, front colour camera 69.6 deg (SPEC 3). Two arena sizes because
# the final dimensions are TBC (booklet K3). Turn rate 0.5 rad/s is the old
# assumption; 0.9 rad/s is the 90th percentile of in-place turning in the
# lab_walk bag (operator-driven, so not the robot's limit).
FRONT_V51 = [(0.0, np.radians(69.6), 4.0, False)] + W.CAMERAS[1:]
CELLS51_BASE = {**CELLS_BASE, 'time_limit_s': 360.0, 'detour_budget_s': 90.0,
                'known_grid': True,
                '_world': dict(COVER_RANGE_M=2.0, PRINT_RANGE_M=2.0,
                               CAMERAS=FRONT_V51)}
ARENA51 = {
    'large': dict(pitch=(1.02, 1.02), nx=(10, 15), ny=(7, 11), n_terrain=4),
    'small': dict(pitch=(1.02, 1.02), nx=(6, 9), ny=(5, 7), n_terrain=4),
    # Owner, 2026-11-17: the real arena is small, under 20 cells in total.
    'tiny': dict(pitch=(1.02, 1.02), nx=(4, 6), ny=(3, 5), n_terrain=4),
}
CELLS51_VARIANTS = {
    'frontiers_only': dict(visual_coverage=False),
    'coverage': dict(),
    'coverage_no_turn': dict(centre_turn_rad=0.0),
    'coverage_fast_turn': dict(turn_rps=0.9),
    'all_cells': dict(pass_centres=True),
    'all_cells_fast_no_turn': dict(pass_centres=True, turn_rps=0.9,
                                   centre_turn_rad=0.0),
    'all_cells_unlimited': dict(pass_centres=True, turn_rps=0.9,
                                centre_turn_rad=0.0, time_limit_s=1500.0),
    # Walking speed sensitivity: 0.3 m/s is an assumption; the lab_walk bag
    # shows a 90th percentile of 0.32 m/s and a maximum of 1.08 m/s.
    'frontiers_only_0.5mps': dict(visual_coverage=False, speed_mps=0.5,
                                  turn_rps=0.9),
    'all_cells_0.5mps': dict(pass_centres=True, speed_mps=0.5, turn_rps=0.9,
                             centre_turn_rad=0.0),
    'all_cells_0.5mps_unlimited': dict(pass_centres=True, speed_mps=0.5,
                                       turn_rps=0.9, centre_turn_rad=0.0,
                                       time_limit_s=1500.0),
}
CELLS51_EXPERIMENTS: Dict[str, Dict] = {
    f'{size}_{name}': {**CELLS51_BASE, **v, '_arena': ARENA51[size]}
    for size in ARENA51 for name, v in CELLS51_VARIANTS.items()}
SEG_KW = {
    'grid': {},
    'cells': {'pockets': dict(min_enclosed=0.75)},
    'small': {'pockets': dict(min_enclosed=0.75),
              'wall_lines': dict(max_gap_m=0.65, min_wall_m=0.15,
                                 min_room_m2=0.2),
              'wall_lines_aligned': dict(max_gap_m=0.65, min_wall_m=0.15,
                                         min_room_m2=0.2),
              'door_width': dict(door_max_m=0.65, min_room_m2=0.2),
              'morphological': dict(min_room_m2=0.2),
              'distance': dict(min_room_m2=0.2)},
}
STRESS = {
    'rf_vlm_8s': ('VLM_LATENCY_S', 8.0),
    'rf_detect_0.3': ('DETECT_P', 0.3),
}


DEFAULTS = {attr: getattr(W, attr) for attr in
            ('VLM_LATENCY_S', 'DETECT_P', 'COVER_RANGE_M', 'PRINT_RANGE_M',
             'CAMERAS')}


def experiments(layout: str) -> Dict[str, Dict]:
    """Configurations for a layout (small-room runs share SMALL_BASE)."""
    if layout == 'small':
        return {k: {**SMALL_BASE, **v} for k, v in SMALL_EXPERIMENTS.items()}
    if layout == 'cells':
        return {k: {**CELLS_BASE, **v} for k, v in CELLS_EXPERIMENTS.items()}
    if layout == 'cells51':
        return CELLS51_EXPERIMENTS
    return EXPERIMENTS


def one(job: Tuple[str, int, str]) -> Dict:
    name, seed, layout = job
    # Pool workers are reused: restore module constants every job.
    for attr, val in DEFAULTS.items():
        setattr(W, attr, val)
    A.CELLS.clear()
    A.CELLS.update(A.CELLS_DEFAULT)
    if name in STRESS:
        attr, val = STRESS[name]
        setattr(W, attr, val)
        base = SMALL_BASE if layout == 'small' else {}
        params = M.Params(**{**base, 'strategy': 'room_first'})
    else:
        cfg = dict(experiments(layout)[name])
        for attr, val in cfg.pop('_world', {}).items():
            setattr(W, attr, val)
        A.CELLS.update(cfg.pop('_arena', {}))
        params = M.Params(**cfg)
    a = A.generate(seed, 'cells' if layout == 'cells51' else layout)
    t0 = time.time()
    m = M.Mission(a, params, seed=seed, snapshot_every_s=60.0).run()
    row = m.metrics()
    row.update(experiment=name, seed=seed, layout=layout,
               wall_s=time.time() - t0)
    # Segmentation on partial maps (snapshots), every method.
    if name == 'room_first':
        seg = {k: [] for k in R.METHODS}
        free = a.grid == A.FREE
        for _, mp, _, _ in m.log.snapshots:
            valid = (mp == 0) & free
            if valid.sum() < 2000:
                continue
            for k, f in R.METHODS.items():
                kw = SEG_KW[layout].get(k, {})
                seg[k].append(R.score(f(mp, **kw), a.rooms, valid)['miou'])
        for k, v in seg.items():
            row[f'seg_{k}'] = float(np.nanmean(v)) if v else float('nan')
    return row


KEYS51 = ['completed', 'time_s', 'cells_passed_frac', 'cells_open',
          'rooms_seen_frac', 'nav_points_v51', 'terrain', 'stairs',
          'curtains', 'survivors', 'path_m', 'recoveries']


def summarise(rows: List[Dict], out: str, layout: str = 'grid') -> str:
    for r in rows:
        r.setdefault('rooms_seen_frac',
                     r['rooms_seen'] / max(r['rooms_total'], 1))
    keys = KEYS51 if layout == 'cells51' else [
        'completed', 'time_s', 'points', 'explored_frac', 'rooms_covered',
        'rooms_viewed', 'rooms_seen', 'recoveries', 'stumbles', 'trips',
        'stairs_aborts',
        'survivors', 'qr', 'rooms_typed', 'stairs', 'curtains', 'terrain',
        'detours_accepted', 'detour_time_s', 'path_m']
    names = list(experiments(layout)) + list(STRESS)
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
    ap.add_argument('--layout', choices=['grid', 'small', 'cells', 'cells51'],
                    default='grid')
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)
    seeds = range(args.first_seed, args.first_seed + args.seeds)
    jobs = [(n, s, args.layout)
            for n in list(experiments(args.layout)) +
            (list(STRESS) if not args.layout.startswith('cells') else [])
            for s in seeds]
    t0 = time.time()
    with Pool(args.jobs) as pool:
        rows = pool.map(one, jobs, chunksize=1)
    fields = sorted({k for r in rows for k in r})
    with open(os.path.join(args.out, 'results.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        w.writerows(rows)
    print(summarise(rows, args.out, args.layout))
    print(f'{len(rows)} runs in {time.time() - t0:.0f} s')


if __name__ == '__main__':
    main()
