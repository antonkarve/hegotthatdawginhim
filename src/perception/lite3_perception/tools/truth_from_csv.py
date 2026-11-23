#!/usr/bin/env python3
r"""
Convert a walk's items.csv and stops.csv into truth.yaml (spec section 15).

Re-derives map -> arena from the bag: the median map -> base_link pose over
the 'start' stop, z on the floor at --base-height. This replaces the bag's
recorded map -> arena on replay. Then compares the SLAM pose at each stop
inside --pose-valid with the annotated position, and lists soft problems
(core/truth.py consistency()). The output is validated before it is written.

Usage (workspace sourced):
  python3 tools/truth_from_csv.py docs/perception/truth/walk_cells_A_<date> \
      --bag bags/walk_cells_A_<date> --layout A --base-height 0.34 \
      [--pose-valid 0 76.6] [--start-note "..."] [--cell-offset 0 1]

--cell-offset I J: the CSVs use the annotator's own grid, in which the start
cell (the arena origin) is cell (I, J); every cell, position and task cell
is shifted into arena before conversion. Axes must already agree.
"""

import argparse
import csv
import math
import os
import sys

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from tf2_msgs.msg import TFMessage
import yaml

from lite3_perception.core.cells import load_cell_pitch
from lite3_perception.core.competition import load_competition
from lite3_perception.core.projection import invert, make_transform
from lite3_perception.core.tf_tree import StaticTree
from lite3_perception.core.truth import (
    arena_block, arena_from_poses, consistency, csv_to_truth, parse_truth,
    shift_rows, tasks_from_csv, TruthError)

PACKAGE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CONFIG = os.path.join(PACKAGE, 'config')
ARENA = os.path.join(PACKAGE, '..', '..', 'lite3_bringup', 'config',
                     'arena.yaml')


def read_poses(bag, map_frame, base_frame, until_s):
    """[(bag seconds, map -> base 4 x 4, recorded map -> arena or None)]."""
    info = rosbag2_py.Info().read_metadata(bag, '')
    bag_start = info.starting_time.nanoseconds / 1e9
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag,
                                          storage_id=info.storage_identifier),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    reader.set_filter(rosbag2_py.StorageFilter(topics=['/tf', '/tf_static']))
    tree, out, recorded = StaticTree(), [], None
    while reader.has_next():
        topic, data, t_ns = reader.read_next()
        t = t_ns / 1e9 - bag_start
        if t > until_s:
            break
        moved = False
        for tf in deserialize_message(data, TFMessage).transforms:
            tr, q = tf.transform.translation, tf.transform.rotation
            m = make_transform([tr.x, tr.y, tr.z], [q.x, q.y, q.z, q.w])
            if tf.child_frame_id == 'arena':
                recorded = m
                continue
            tree.add(tf.header.frame_id, tf.child_frame_id, m)
            moved = moved or tf.child_frame_id == base_frame
        if moved and map_frame in tree.frames():
            pose = tree.lookup(map_frame, base_frame)
            if pose is not None:
                out.append((t, pose))
    return out, recorded


def main() -> int:
    """Write truth.yaml next to the CSVs; exit 1 on an invalid annotation."""
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    parser.add_argument('folder', help='folder with items.csv and stops.csv')
    parser.add_argument('--bag', required=True)
    parser.add_argument('--layout', required=True)
    parser.add_argument('--base-height', type=float, required=True,
                        help='standing base_link height above the floor (m)')
    parser.add_argument('--pose-valid', type=float, nargs=2,
                        metavar=('START', 'END'),
                        help='bag seconds in which SLAM is trusted')
    parser.add_argument('--start-note', default='')
    parser.add_argument('--map-frame', default='map')
    parser.add_argument('--base-frame', default='base_link')
    parser.add_argument('--arena', default=ARENA,
                        help='shared arena.yaml with cell_pitch_m')
    parser.add_argument('--cell-offset', type=int, nargs=2, metavar=('I', 'J'),
                        help="the start cell's index in the CSVs' grid")
    parser.add_argument('--out', help='default: <folder>/truth.yaml')
    args = parser.parse_args()

    rows = {}
    for name in ('items', 'stops'):
        with open(os.path.join(args.folder, name + '.csv'),
                  encoding='utf-8-sig', newline='') as f:
            rows[name] = list(csv.DictReader(f))
    comp = load_competition(os.path.join(CONFIG, 'competition.yaml'))
    pitch = load_cell_pitch(args.arena)
    if args.cell_offset:
        for name in rows:
            rows[name] = shift_rows(rows[name], args.cell_offset, pitch)
    bag_name = os.path.basename(os.path.normpath(args.bag))
    try:
        data = csv_to_truth(rows['items'], rows['stops'], bag_name,
                            args.layout)
    except TruthError as e:
        print(f'error: {e}', file=sys.stderr)
        return 1
    start = next((s for s in data['stops'] if 'start' in s['kinds']), None)
    if start is None:
        print('error: stops.csv has no start stop', file=sys.stderr)
        return 1

    last = max(s['t'][1] for s in data['stops'])
    poses, recorded = read_poses(args.bag, args.map_frame, args.base_frame,
                                 last + 1.0)
    still = [p for t, p in poses if start['t'][0] <= t <= start['t'][1]]
    if not still:
        print('error: no map -> base_link pose in the start stop',
              file=sys.stderr)
        return 1
    arena = arena_from_poses(still, args.base_height)
    t0, t1 = start['t']
    head = {'bag': data.pop('bag'), 'layout': data.pop('layout')}
    if args.start_note:
        head['start_pose_note'] = args.start_note
    head['arena'] = arena_block(
        arena, f'median {args.map_frame} -> {args.base_frame} over the '
        f'start stop ({t0:g}-{t1:g} s, {len(still)} poses), base height '
        f'{args.base_height} m; replaces the bag map -> arena on replay')
    if args.pose_valid:
        head['pose_valid_s'] = list(args.pose_valid)
    if args.cell_offset:
        head['notes'] = (f'CSVs annotated on a grid whose cell '
                         f'{tuple(args.cell_offset)} is the start cell; '
                         f'shifted into arena here')
    data = {**head, **data}
    tasks_csv = os.path.join(args.folder, 'tasks.csv')
    if os.path.isfile(tasks_csv):
        with open(tasks_csv, encoding='utf-8-sig', newline='') as f:
            task_rows = list(csv.DictReader(f))
        if args.cell_offset:
            task_rows = shift_rows(task_rows, args.cell_offset, pitch)
        data['tasks'] = tasks_from_csv(task_rows)
    try:
        truth = parse_truth(data, comp.vocab,
                            [t.task_id for t in comp.tasks])
    except TruthError as e:
        print(f'error: {e}', file=sys.stderr)
        return 1

    if recorded is not None:
        d = invert(recorded) @ arena
        print(f'bag map -> arena differs by x {d[0, 3]:+.3f} y {d[1, 3]:+.3f} '
              f'yaw {math.degrees(math.atan2(d[1, 0], d[0, 0])):+.2f} deg '
              f'(new arena in the recorded one)')
    print('stop                annotated        SLAM (re-zeroed)    diff')
    to_arena = invert(arena)
    for stop in truth.stops:
        mid = [p for t, p in poses if stop.t[0] <= t <= stop.t[1]]
        if not mid or not truth.pose_valid(stop.t[1]):
            slam = 'pose not valid' if mid else 'no pose'
            print(f'{stop.t[0]:6.1f}-{stop.t[1]:6.1f} s  {stop.xy}  {slam}')
            continue
        xy = np.median([(to_arena @ p)[:2, 3] for p in mid], axis=0)
        yaw = np.median([math.degrees(math.atan2((to_arena @ p)[1, 0],
                                                 (to_arena @ p)[0, 0]))
                         for p in mid])
        diff = ('' if stop.xy is None else
                f'{math.hypot(xy[0] - stop.xy[0], xy[1] - stop.xy[1]):.2f} m')
        print(f'{stop.t[0]:6.1f}-{stop.t[1]:6.1f} s  {stop.xy}  '
              f'({xy[0]:5.2f}, {xy[1]:5.2f}) yaw {yaw:4.0f}  {diff}')
    problems = consistency(truth, pitch)
    for p in problems:
        print(f'check: {p}')

    out = args.out or os.path.join(args.folder, 'truth.yaml')
    with open(out, 'w', encoding='utf-8') as f:
        f.write('# Generated by tools/truth_from_csv.py from items.csv and '
                'stops.csv; edit those and regenerate.\n')
        yaml.safe_dump(data, f, sort_keys=False, allow_unicode=True,
                       default_flow_style=None, width=100)
    print(f'wrote {out}: {len(truth.cells)} cells, {len(truth.items)} items, '
          f'{len(truth.stops)} stops, {len(problems)} checks')
    return 0


if __name__ == '__main__':
    sys.exit(main())
