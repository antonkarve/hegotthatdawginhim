#!/usr/bin/env python3
"""
List persistent detections from a bag's /perception/located, per track.

For P2 H2 and H3. Each detection is tracked per camera, with the
reporter's persistence settings (perception.yaml). For each persistent
track the tool prints the camera, its time span from the bag start, its cell
(margin bias and snap, spec 8.1), mean arena position, range, box-top height,
and the share of its detections that passed the height check.

Usage (workspace sourced):
  python3 tools/located_report.py ~/bags/walk_cells_<date> [--from 30 --to 60]
"""

import argparse
import math
import os
import sys

from ament_index_python.packages import get_package_share_directory
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
import yaml

from lite3_perception.core.cells import load_cell_pitch, point_target_cell
from lite3_perception.core.geometry import Box
from lite3_perception.core.tracking import Tracker
from lite3_perception_interfaces.msg import LocatedDetectionArray


def _settings():
    share = get_package_share_directory('lite3_perception')
    with open(os.path.join(share, 'config', 'perception.yaml'), 'r') as f:
        cfg = yaml.safe_load(f)
    r = cfg['reporter']['ros__parameters']
    tracking = dict(iou_threshold=r['track_iou'],
                    persist_frames=r['persist_frames'],
                    persist_window_s=r['persist_window_s'],
                    max_age_s=r['track_max_age_s'])
    return tracking, r['cell_margin_threshold_m'], r['cell_bias_m']


def main() -> int:
    """Print the persistent tracks; exit 1 if the bag has none."""
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    parser.add_argument('bag')
    parser.add_argument('--classes', nargs='+', default=['survivor'])
    parser.add_argument('--from', dest='t_from', type=float, default=0.0,
                        help='seconds from the bag start')
    parser.add_argument('--to', dest='t_to', type=float, default=math.inf)
    args = parser.parse_args()

    tracking, threshold, bias = _settings()
    pitch = load_cell_pitch(os.path.join(
        get_package_share_directory('lite3_bringup'), 'config', 'arena.yaml'))
    info = rosbag2_py.Info().read_metadata(args.bag, '')
    t_bag = info.starting_time.nanoseconds * 1e-9
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=args.bag,
                                          storage_id=info.storage_identifier),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    reader.set_filter(rosbag2_py.StorageFilter(topics=['/perception/located']))

    trackers, tracks = {}, {}
    origin = None
    while reader.has_next():
        _, data, _ = reader.read_next()
        msg = deserialize_message(data, LocatedDetectionArray)
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if origin is None:
            # Stamps from a replay (sim time) are not on the recording's
            # clock; then times count from the first message instead.
            origin = t_bag if abs(stamp - t_bag) < 60.0 else stamp
            if origin != t_bag:
                print('stamps are not on the bag clock: times are from the '
                      'first message')
        if not msg.detections:
            continue
        rel = stamp - origin
        cam = msg.detections[0].camera
        tracker = trackers.setdefault(cam, Tracker(**tracking))
        boxes = [(d.class_name, Box(d.bbox.center.position.x,
                                    d.bbox.center.position.y, d.bbox.size_x,
                                    d.bbox.size_y)) for d in msg.detections]
        for d, a in zip(msg.detections, tracker.update(stamp, boxes)):
            if (d.class_name not in args.classes or not a.persistent
                    or not args.t_from <= rel <= args.t_to):
                continue
            tracks.setdefault((cam, a.track_id), []).append((rel, d))

    if not tracks:
        print('no persistent tracks in range', file=sys.stderr)
        return 1
    print(f'{"camera":6s} {"track":>5s} {"from s":>7s} {"to s":>7s} '
          f'{"n":>4s} {"pos%":>5s} {"cell":>8s} {"x":>6s} {"y":>6s} '
          f'{"range":>6s} {"top":>5s} {"valid%":>6s}')
    for (cam, tid), items in sorted(tracks.items(),
                                    key=lambda kv: kv[1][0][0]):
        located = [d for _, d in items if d.has_position]
        valid = sum(1 for _, d in items if d.valid)
        line = (f'{cam:6s} {tid:5d} {items[0][0]:7.1f} {items[-1][0]:7.1f} '
                f'{len(items):4d} {100 * len(located) / len(items):5.0f} ')
        if located:
            pos = np.array([[d.position.x, d.position.y] for d in located])
            camxy = np.array([[d.camera_position.x, d.camera_position.y]
                              for d in located])
            cells = [point_target_cell(p, c, pitch, threshold, bias)
                     for p, c in zip(pos, camxy)]
            cell = max(set(cells), key=cells.count)
            tops = [d.top_height_m for d in located
                    if math.isfinite(d.top_height_m)]
            line += (f'{str(cell):>8s} {pos[:, 0].mean():6.2f} '
                     f'{pos[:, 1].mean():6.2f} '
                     f'{np.mean([d.range_m for d in located]):6.2f} '
                     f'{(np.median(tops) if tops else math.nan):5.2f} ')
        else:
            line += f'{"-":>8s} {"":>6s} {"":>6s} {"":>6s} {"":>5s} '
        line += f'{100 * valid / len(items):6.0f}'
        print(line)
    return 0


if __name__ == '__main__':
    sys.exit(main())
