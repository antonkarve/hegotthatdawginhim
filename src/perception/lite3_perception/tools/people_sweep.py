#!/usr/bin/env python3
r"""
People sweep: list the survivor tracks of a walk that match no print.

Replays the bag through perception (or reuses a replay cache), tracks the
located survivor detections with the reporter's persistence settings, and
keeps the tracks the reporter would vote with (at least one valid,
positioned detection, as the reporter votes per detection). Each is
matched to the prints in truth.yaml (core/bag_eval.py people_sweep). The unmatched ones are the candidates: a
real person, a print missing from truth.yaml, or something else. The owner
labels them in candidates.csv instead of annotating every time people
walked past the arena.

Writes to --out:
  candidates.csv   one row per candidate, with an empty label column
                   (person, print or other)
  c<n>.jpg         the candidate's largest box on its camera's image
  summary.txt      matched tracks, candidates, accepted tracks never positioned

Usage (workspace sourced; ROS_LOCALHOST_ONLY=1 and an unused
ROS_DOMAIN_ID if the replay has to run):
  python3 tools/people_sweep.py bags/walk_cells_A_<date> \
      --truth docs/perception/truth/walk_cells_A_<date>/truth.yaml \
      --cache ~/perception_logs/<run>/replay --out ~/perception_logs/<run>/sweep \
      [--start 0 --end 92.3] [--match-m 0.5] [--cell-offset 0 1]

--start/--end default to the truth's pose_valid_s. --cell-offset adds
map_cell_i/map_cell_j columns in the annotator's grid (truth_from_csv.py).
"""

import argparse
import csv
import math
import os
import sys

from ament_index_python.packages import get_package_share_directory
import cv2
from lite3_perception.core.bag_eval import people_sweep
from lite3_perception.core.cells import load_cell_pitch
from lite3_perception.core.competition import load_competition
from lite3_perception.core.images import decode_compressed, ImageDecodeError
from lite3_perception.core.truth import load_truth
from lite3_perception.replay import cached_replay, walk_extrinsics
from rclpy.serialization import deserialize_message
import rosbag2_py
from sensor_msgs.msg import CompressedImage
import yaml

TOPICS = {
    'front': ['/camera/color/image_raw/compressed'],
    'left': ['/bag/cam_left/image_raw/compressed',
             '/cam_left/image_raw/compressed'],
    'right': ['/bag/cam_right/image_raw/compressed',
              '/cam_right/image_raw/compressed'],
}


def nearest_images(bag, wanted):
    """{(camera, t): BGR image} nearest by header stamp, bag seconds."""
    if not wanted:
        return {}
    info = rosbag2_py.Info().read_metadata(bag, '')
    bag_start = info.starting_time.nanoseconds / 1e9
    present = {t.topic_metadata.name for t in info.topics_with_message_count
               if t.message_count}
    topic_of = {}
    for camera in {c for c, _ in wanted}:
        topic = next((t for t in TOPICS[camera] if t in present), None)
        if topic:
            topic_of[topic] = camera
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag,
                                          storage_id=info.storage_identifier),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(topic_of)))
    best = {}
    while reader.has_next():
        topic, data, _ = reader.read_next()
        camera = topic_of.get(topic)
        if camera is None:
            continue
        msg = deserialize_message(data, CompressedImage)
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9 - bag_start
        for key in wanted:
            if key[0] == camera:
                gap = abs(t - key[1])
                if key not in best or gap < best[key][0]:
                    best[key] = (gap, bytes(msg.data))
    out = {}
    for key, (_, data) in best.items():
        try:
            out[key] = decode_compressed(data)
        except ImageDecodeError:
            pass
    return out


def fmt(value, digits=2):
    """Blank for None or NaN, else rounded."""
    if value is None or (isinstance(value, float) and math.isnan(value)):
        return ''
    return f'{value:.{digits}f}'


def main() -> int:
    """Run the sweep; exit 1 if the truth or the bag cannot be used."""
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    parser.add_argument('bag')
    parser.add_argument('--truth', required=True)
    parser.add_argument('--cache', required=True,
                        help='replay cache file (made if missing)')
    parser.add_argument('--out', required=True)
    parser.add_argument('--start', type=float)
    parser.add_argument('--end', type=float)
    parser.add_argument('--match-m', type=float, default=0.5,
                        help='a track within this of a print matches it')
    parser.add_argument('--cell-offset', type=int, nargs=2,
                        metavar=('I', 'J'), default=None)
    args = parser.parse_args()

    share = get_package_share_directory('lite3_perception')
    comp = load_competition(os.path.join(share, 'config', 'competition.yaml'))
    truth = load_truth(args.truth, comp.vocab,
                       [t.task_id for t in comp.tasks])
    pitch = load_cell_pitch(os.path.join(
        get_package_share_directory('lite3_bringup'), 'config', 'arena.yaml'))
    with open(os.path.join(share, 'config', 'perception.yaml')) as f:
        p = yaml.safe_load(f)['reporter']['ros__parameters']
    tracking = dict(iou_threshold=p['track_iou'],
                    persist_frames=p['persist_frames'],
                    persist_window_s=p['persist_window_s'],
                    max_age_s=p['track_max_age_s'])
    valid = truth.pose_valid_s or (0.0, None)
    start = args.start if args.start is not None else valid[0]
    end = args.end if args.end is not None else (
        valid[1] if valid[1] is not None else math.inf)

    records, _ = cached_replay(args.bag, truth.arena, args.cache,
                               extrinsics=walk_extrinsics(args.truth))
    tracks = people_sweep(truth, records, tracking, pitch,
                          p['cell_margin_threshold_m'], p['cell_bias_m'],
                          start, end, args.match_m)
    accepted = [s for s in tracks if s.accepted]
    candidates = [s for s in accepted if s.print_id is None]
    unpositioned = [s for s in tracks if s.valid and not s.positions]

    os.makedirs(args.out, exist_ok=True)
    images = nearest_images(args.bag, {(s.camera, s.best.t)
                                       for s in candidates})
    di, dj = args.cell_offset or (0, 0)
    fields = ['id', 'camera', 't_first_s', 't_last_s', 'image_t_s',
              'detections', 'valid', 'x_m', 'y_m', 'cell_i', 'cell_j',
              'range_m', 'top_height_m', 'robot_x_m', 'robot_y_m']
    if args.cell_offset:
        fields += ['map_cell_i', 'map_cell_j']
    fields += ['image', 'label', 'notes']
    with open(os.path.join(args.out, 'candidates.csv'), 'w',
              newline='') as f:
        w = csv.DictWriter(f, fields, lineterminator='\n')
        w.writeheader()
        for n, s in enumerate(candidates, start=1):
            cid = f'c{n}'
            row = {'id': cid, 'camera': s.camera,
                   't_first_s': fmt(s.t_first, 1),
                   't_last_s': fmt(s.t_last, 1),
                   'image_t_s': fmt(s.best.t, 2),
                   'detections': s.detections, 'valid': s.valid,
                   'x_m': fmt(s.xy[0]), 'y_m': fmt(s.xy[1]),
                   'cell_i': s.cell[0], 'cell_j': s.cell[1],
                   'range_m': fmt(s.range_m),
                   'top_height_m': fmt(s.top_height_m),
                   'robot_x_m': fmt(s.robot_xy[0]),
                   'robot_y_m': fmt(s.robot_xy[1])}
            if args.cell_offset:
                row['map_cell_i'] = s.cell[0] + di
                row['map_cell_j'] = s.cell[1] + dj
            img = images.get((s.camera, s.best.t))
            if img is not None:
                cx, cy, bw, bh = s.best.box
                cv2.rectangle(img, (int(cx - bw / 2), int(cy - bh / 2)),
                              (int(cx + bw / 2), int(cy + bh / 2)),
                              (0, 0, 255), 3)
                text = (f'{cid} {s.camera} {s.best.t:.1f} s  xy '
                        f'({s.xy[0]:.2f}, {s.xy[1]:.2f}) cell {s.cell}  '
                        f'range {s.range_m:.2f} m')
                cv2.putText(img, text, (10, 30), cv2.FONT_HERSHEY_SIMPLEX,
                            0.8, (0, 0, 0), 4)
                cv2.putText(img, text, (10, 30), cv2.FONT_HERSHEY_SIMPLEX,
                            0.8, (255, 255, 255), 2)
                row['image'] = f'{cid}.jpg'
                cv2.imwrite(os.path.join(args.out, row['image']), img)
            w.writerow(row)

    lines = [f'window {start:g}-{end:g} s, match within {args.match_m} m',
             f'{len(tracks)} persistent survivor tracks, {len(accepted)} '
             f'accepted (a valid, positioned detection), {len(candidates)} match '
             f'no print, {len(unpositioned)} with valid detections but never '
             f'positioned',
             'matched:']
    lines += [f'  {s.camera}#{s.track_id} {s.t_first:.1f}-{s.t_last:.1f} s '
              f'-> {s.print_id} at ({s.xy[0]:.2f}, {s.xy[1]:.2f})'
              for s in accepted if s.print_id]
    lines.append('candidates:')
    lines += [f'  c{n} {s.camera}#{s.track_id} {s.t_first:.1f}-'
              f'{s.t_last:.1f} s, {s.detections} dets, xy ({s.xy[0]:.2f}, '
              f'{s.xy[1]:.2f}) cell {s.cell}, range {s.range_m:.2f} m, top '
              f'{s.top_height_m:.2f} m'
              for n, s in enumerate(candidates, start=1)]
    with open(os.path.join(args.out, 'summary.txt'), 'w') as f:
        f.write('\n'.join(lines) + '\n')
    print('\n'.join(lines))
    print(f'wrote {args.out}/candidates.csv')
    return 0


if __name__ == '__main__':
    sys.exit(main())
