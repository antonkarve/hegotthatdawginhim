#!/usr/bin/env python3
r"""
Calibrate a side camera's intrinsics from a checkerboard bag (P2 task 6).

Reads the camera's images from the bag (compressed or raw), finds the board
in sampled frames, keeps views where the board was held still, picks a
well-spread set, fits plumb_bob, rational_polynomial and equidistant, and
compares them on held-out views. Writes the chosen (or --model) result as a
camera_info YAML for v4l2_camera's camera_info_url.

Usage (workspace sourced):
  python3 tools/calibrate_intrinsics.py ~/bags/p2_calib_left_<date> \\
      --camera left --board 7x9 --square 0.020 \\
      --out src/perception/lite3_perception/config/calibration/cam_left.yaml
"""

import argparse
import sys

import cv2
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import CompressedImage, Image
import yaml

from lite3_perception.core.images import decode_compressed, decode_raw
from lite3_perception.core.intrinsics import (
    board_points, calibrate, camera_info_yaml, choose, find_corners,
    is_still, MODELS, select_views, sharpness, thin_views, View)


def _frames(bag, topic):
    info = rosbag2_py.Info().read_metadata(bag, '')
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag,
                                          storage_id=info.storage_identifier),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    if topic not in types:
        raise SystemExit(f'{topic} not in {bag}; topics: {sorted(types)}')
    reader.set_filter(rosbag2_py.StorageFilter(topics=[topic]))
    compressed = types[topic].endswith('CompressedImage')
    while reader.has_next():
        _, data, _ = reader.read_next()
        if compressed:
            msg = deserialize_message(data, CompressedImage)
            img = decode_compressed(bytes(msg.data))
        else:
            msg = deserialize_message(data, Image)
            img = decode_raw(bytes(msg.data), msg.width, msg.height, msg.step,
                             msg.encoding)
        yield msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9, img


def _coverage(views, width, height, grid=(8, 6)):
    hit = np.zeros(grid[::-1], dtype=bool)
    for v in views:
        gx = np.clip((v.corners[:, 0] / width * grid[0]).astype(int), 0,
                     grid[0] - 1)
        gy = np.clip((v.corners[:, 1] / height * grid[1]).astype(int), 0,
                     grid[1] - 1)
        hit[gy, gx] = True
    return float(hit.mean()), hit


def main() -> int:
    """Calibrate and write the YAML; exit 1 if too few views."""
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    parser.add_argument('bag')
    parser.add_argument('--camera', required=True, choices=['left', 'right'])
    parser.add_argument('--topic', default='',
                        help='image topic (default /cam_<camera>/image_raw, '
                        'compressed if present)')
    parser.add_argument('--board', default='7x9',
                        help='inner corners, columns x rows')
    parser.add_argument('--square', type=float, required=True,
                        help='measured square size (m)')
    parser.add_argument('--sample-hz', type=float, default=5.0)
    parser.add_argument('--still-px', type=float, default=1.5,
                        help='max mean corner motion between samples')
    parser.add_argument('--views', choices=['spread', 'all-still'],
                        default='spread',
                        help='spread: the sharpest view per pose bucket; '
                        'all-still: every still view, --thin-s apart, for '
                        'recordings with too few distinct poses')
    parser.add_argument('--thin-s', type=float, default=0.5,
                        help='minimum time between views with all-still (s)')
    parser.add_argument('--max-views', type=int, default=40)
    parser.add_argument('--min-views', type=int, default=15)
    parser.add_argument('--model', choices=MODELS,
                        help='write this model instead of the automatic pick')
    parser.add_argument('--distortion-from',
                        help='camera_info YAML (plumb_bob) whose distortion '
                        'is kept; only K is fitted. For a unit of the same '
                        'lens whose bag does not reach the image corners')
    parser.add_argument('--out', help='camera_info YAML to write')
    parser.add_argument('--note', default='',
                        help='comment written at the top of the YAML')
    args = parser.parse_args()

    cols, rows = (int(x) for x in args.board.lower().split('x'))
    topics = ([args.topic] if args.topic else
              [f'/cam_{args.camera}/image_raw/compressed',
               f'/cam_{args.camera}/image_raw'])
    info = rosbag2_py.Info().read_metadata(args.bag, '')
    present = {t.topic_metadata.name for t in info.topics_with_message_count}
    topic = next((t for t in topics if t in present), topics[0])

    period = 1.0 / args.sample_hz
    next_t, last = None, None
    candidates, sampled, found = [], 0, 0
    width = height = 0
    for stamp, img in _frames(args.bag, topic):
        if next_t is not None and stamp < next_t:
            continue
        next_t = stamp + period
        sampled += 1
        gray = img if img.ndim == 2 else cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        height, width = gray.shape
        corners = find_corners(gray, cols, rows)
        if corners is None:
            last = None
            continue
        found += 1
        if last is not None and is_still(corners, last, args.still_px):
            candidates.append(View(stamp, corners, sharpness(gray)))
        last = corners
    print(f'{topic}: {sampled} frames sampled at {args.sample_hz} Hz, board '
          f'found in {found}, still in {len(candidates)}; image {width} x '
          f'{height}')
    if args.views == 'all-still':
        views = thin_views(candidates, args.thin_s)
    else:
        views = select_views(candidates, width, height, args.max_views)
    cover, hit = _coverage(views, width, height)
    print(f'{len(views)} views selected; image coverage {cover:.0%} '
          '(8 x 6 grid, X = covered):')
    for row in hit:
        print('   ' + ''.join('X' if c else '.' for c in row))
    if len(views) < args.min_views:
        print(f'too few views (need {args.min_views}); record again with '
              'more still poses', file=sys.stderr)
        return 1
    if cover < 0.7:
        print('warning: under 70% of the image covered; edges and corners '
              'decide the distortion model, so record again if you can')

    board = board_points(cols, rows, args.square)
    fixed_d = None
    if args.distortion_from:
        with open(args.distortion_from, encoding='utf-8') as f:
            src = yaml.safe_load(f)
        if src['distortion_model'] != 'plumb_bob':
            raise SystemExit('--distortion-from needs a plumb_bob file')
        fixed_d = src['distortion_coefficients']['data']
        print(f'distortion fixed from {args.distortion_from}: {fixed_d}')
    results = []
    for model in (['plumb_bob'] if fixed_d is not None else MODELS):
        try:
            r = calibrate(model, board, views, width, height,
                          fixed_d=fixed_d)
        except cv2.error as e:
            print(f'{model}: failed ({e.err})')
            continue
        results.append(r)
        print(f'{model:20s} fx {r.k[0, 0]:8.2f} fy {r.k[1, 1]:8.2f} '
              f'cx {r.k[0, 2]:7.2f} cy {r.k[1, 2]:7.2f}  '
              f'train RMS {r.train_rms:.3f} px  test RMS {r.test_rms:.3f} px')
    if not results:
        return 1
    pick = (next(r for r in results if r.model == args.model)
            if args.model else choose(results))
    print(f'chosen: {pick.model}' + ('' if args.model else
                                     ' (simplest model within 10% on test)'))
    if args.out:
        with open(args.out, 'w', encoding='utf-8') as f:
            for line in args.note.splitlines():
                f.write(f'# {line}\n')
            yaml.safe_dump(camera_info_yaml(pick, width, height,
                                            f'cam_{args.camera}'),
                           f, sort_keys=False, default_flow_style=None)
        print(f'wrote {args.out}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
