#!/usr/bin/env python3
r"""
Sample camera frames from bags for detector training (P8, task 1).

Streams each bag once and keeps, per camera, the first frame at or after
every --period seconds of bag time, skipping a frame that differs from the
camera's last kept frame by less than --min-change (mean absolute grey
difference on a 64 x 36 thumbnail, 0-255), so still periods give few
near-identical frames. Images are written as JPEG under
<out>/images/<bag>/<camera>_<bag seconds>.jpg and listed in
<out>/index.csv (file, bag, camera, t_s, split), appended across runs.

Usage (workspace sourced):
  python3 tools/dataset_frames.py bags/walk_cells_A_2026-11-23 --out bags/p8_dataset \
      --split train [--period 1.0] [--rotate-180 left]
  python3 tools/dataset_frames.py bags/depth_rgb_snapshots --out bags/p8_dataset \
      --split train            # a folder of JPEGs is copied as it is
"""

import argparse
import csv
import os
import sys

import cv2
import numpy as np
from rclpy.serialization import deserialize_message
import rosbag2_py
from sensor_msgs.msg import CompressedImage

from lite3_perception.core.images import decode_compressed, ImageDecodeError

TOPICS = {
    'left': ['/bag/cam_left/image_raw/compressed',
             '/cam_left/image_raw/compressed'],
    'front': ['/camera/color/image_raw/compressed'],
    'right': ['/bag/cam_right/image_raw/compressed',
              '/cam_right/image_raw/compressed'],
}


def thumb(img: np.ndarray) -> np.ndarray:
    """Grey 64 x 36 thumbnail for the change test."""
    return cv2.resize(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY), (64, 36),
                      interpolation=cv2.INTER_AREA).astype(np.float32)


def main() -> int:
    """Write the frames; exit 1 if the bag has no camera topic."""
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    ap.add_argument('bag')
    ap.add_argument('--out', required=True)
    ap.add_argument('--split', required=True, choices=('train', 'eval'))
    ap.add_argument('--period', type=float, default=1.0)
    ap.add_argument('--min-change', type=float, default=3.0)
    ap.add_argument('--rotate-180', nargs='*', default=[],
                    help='cameras mounted upside down in this bag')
    ap.add_argument('--quality', type=int, default=92)
    args = ap.parse_args()

    name = os.path.basename(os.path.normpath(args.bag))
    img_dir = os.path.join(args.out, 'images', name)
    os.makedirs(img_dir, exist_ok=True)
    index = os.path.join(args.out, 'index.csv')
    new_index = not os.path.isfile(index)
    rows = []

    if not os.path.isfile(os.path.join(args.bag, 'metadata.yaml')):
        for f in sorted(os.listdir(args.bag)):
            if f.lower().endswith(('.jpg', '.jpeg', '.png')):
                img = cv2.imread(os.path.join(args.bag, f))
                if img is None:
                    continue
                dst = os.path.join(img_dir, os.path.splitext(f)[0] + '.jpg')
                cv2.imwrite(dst, img, [cv2.IMWRITE_JPEG_QUALITY, args.quality])
                rows.append((os.path.relpath(dst, args.out), name, 'front',
                             '', args.split))
    else:
        info = rosbag2_py.Info().read_metadata(args.bag, '')
        present = {t.topic_metadata.name for t in
                   info.topics_with_message_count if t.message_count}
        topic_cam = {}
        for cam, cands in TOPICS.items():
            topic = next((t for t in cands if t in present), None)
            if topic:
                topic_cam[topic] = cam
        if not topic_cam:
            print(f'{name}: no camera topics', file=sys.stderr)
            return 1
        start = info.starting_time.nanoseconds / 1e9
        reader = rosbag2_py.SequentialReader()
        reader.open(rosbag2_py.StorageOptions(
            uri=args.bag, storage_id=info.storage_identifier),
            rosbag2_py.ConverterOptions('cdr', 'cdr'))
        reader.set_filter(rosbag2_py.StorageFilter(topics=list(topic_cam)))
        next_t = {c: 0.0 for c in topic_cam.values()}
        last = {}
        skipped = 0
        while reader.has_next():
            topic, data, t_ns = reader.read_next()
            cam = topic_cam[topic]
            t = t_ns / 1e9 - start
            if t < next_t[cam]:
                continue
            next_t[cam] = t + args.period
            try:
                img = decode_compressed(bytes(
                    deserialize_message(data, CompressedImage).data))
            except ImageDecodeError:
                continue
            if cam in args.rotate_180:
                img = cv2.rotate(img, cv2.ROTATE_180)
            th = thumb(img)
            if cam in last and float(np.mean(np.abs(th - last[cam]))) < \
                    args.min_change:
                skipped += 1
                continue
            last[cam] = th
            dst = os.path.join(img_dir, f'{cam}_{t:07.2f}.jpg')
            cv2.imwrite(dst, img, [cv2.IMWRITE_JPEG_QUALITY, args.quality])
            rows.append((os.path.relpath(dst, args.out), name, cam,
                         f'{t:.2f}', args.split))
        print(f'{name}: skipped {skipped} near-duplicate frames')

    with open(index, 'a', newline='') as f:
        w = csv.writer(f)
        if new_index:
            w.writerow(['file', 'bag', 'camera', 't_s', 'split'])
        w.writerows(rows)
    print(f'{name}: {len(rows)} frames ({args.split}) in {img_dir}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
