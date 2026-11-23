#!/usr/bin/env python3
"""
Run the detector pipeline offline on camera images from a bag.

Uses the same core/ code as the detector node (decoding, letterbox, OpenVINO,
post-processing, class map), but reads the bag directly: no ROS graph, no
playback timing. Frames are sampled per camera by header stamp.

Writes to --out:
  detections.csv     one row per detection (frames without detections too)
  summary.txt        per camera and bag segment: frames, frames with each class
  <camera>/*.jpg     annotated frames (all sampled frames, or --only-hits)

Usage (workspace sourced):
  python3 tools/detect_bag.py ~/bags/<bag> --out /tmp/detect_out \
      --rotate-180 /cam_left/image_raw/compressed \
      --segments docs/perception/logs/<run>/bag_segments.yaml
"""

import argparse
import csv
import os
import sys
from collections import defaultdict

import cv2
from rclpy.serialization import deserialize_message
import rosbag2_py
from sensor_msgs.msg import CompressedImage, Image
import yaml

from lite3_perception.core.detection import (
    ClassMap, draw_detections, load_yaml, postprocess, preprocess, RateGate)
from lite3_perception.core.images import (
    decode_compressed, decode_raw, downscale_to_width)
from lite3_perception.core.openvino_model import (
    load_model_info, OpenVinoDetector)
from lite3_perception.core.rate_stats import stamp_from_cdr

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEFAULT_TOPICS = ['/camera/color/image_raw/compressed',
                  '/cam_left/image_raw/compressed',
                  '/cam_right/image_raw/compressed']


def camera_name(topic: str) -> str:
    """Short camera name from an image topic."""
    if topic.startswith('/camera/'):
        return 'front'
    parts = topic.strip('/').split('/')
    if parts[0] == 'bag':               # throttled walk-bag topics
        parts = parts[1:]
    return parts[0].replace('cam_', '')


def load_segments(path):
    """Return [(start, end, label)] from a bag_segments.yaml, or []."""
    if not path:
        return []
    with open(path, 'r', encoding='utf-8') as f:
        data = yaml.safe_load(f)
    return [(float(s['start']), float(s['end']), str(s['label']))
            for s in data['segments']]


def segment_of(t: float, segments) -> str:
    """Label of the segment containing t (seconds from bag start)."""
    for start, end, label in segments:
        if start <= t < end:
            return f'{start:g}-{end:g} {label}'
    return 'all' if not segments else 'outside'


def main() -> int:
    """Run the pipeline over the bag."""
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    parser.add_argument('bag')
    parser.add_argument('--out', required=True)
    parser.add_argument('--topics', nargs='+', default=DEFAULT_TOPICS)
    parser.add_argument('--rate-hz', type=float, default=1.0,
                        help='frames per second sampled per camera')
    parser.add_argument('--rotate-180', nargs='*', default=[],
                        metavar='TOPIC',
                        help='topics whose images are upside down')
    parser.add_argument('--model', default=os.path.join(
        PKG, 'models', 'yolo11n_coco_416_openvino'))
    parser.add_argument('--class-map', default='yolo11n_coco')
    parser.add_argument('--score', type=float, default=0.35)
    parser.add_argument('--nms-iou', type=float, default=0.5)
    parser.add_argument('--threads', type=int, default=2)
    parser.add_argument('--segments', default='',
                        help='bag_segments.yaml to label frames by segment')
    parser.add_argument('--only-hits', action='store_true',
                        help='save annotated images only when something '
                             'was detected')
    parser.add_argument('--image-width', type=int, default=640,
                        help='width of saved images')
    args = parser.parse_args()

    info = load_model_info(args.model)
    model = OpenVinoDetector(info, 'CPU', args.threads)
    cmap = ClassMap.build(load_yaml(os.path.join(PKG, 'config',
                                                 'classes.yaml')),
                          args.class_map, info.names)
    segments = load_segments(args.segments)
    meta = rosbag2_py.Info().read_metadata(args.bag, '')
    types = {t.topic_metadata.name: t.topic_metadata.type
             for t in meta.topics_with_message_count}
    missing = [t for t in args.topics if t not in types]
    if missing:
        print(f'not in bag: {missing}', file=sys.stderr)
        return 1

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(
        uri=args.bag, storage_id=meta.storage_identifier),
        rosbag2_py.ConverterOptions('', ''))
    reader.set_filter(rosbag2_py.StorageFilter(topics=args.topics))
    gates = {t: RateGate(args.rate_hz) for t in args.topics}
    os.makedirs(args.out, exist_ok=True)
    for t in args.topics:
        os.makedirs(os.path.join(args.out, camera_name(t)), exist_ok=True)

    bag_start = meta.starting_time.nanoseconds * 1e-9 if hasattr(
        meta.starting_time, 'nanoseconds') else None
    counts = defaultdict(lambda: defaultdict(int))
    rows = []
    first_t = None
    while reader.has_next():
        topic, data, t_ns = reader.read_next()
        t_bag = t_ns * 1e-9
        if first_t is None:
            first_t = bag_start if bag_start is not None else t_bag
        sec, nsec = stamp_from_cdr(data)
        if not gates[topic].offer(sec + nsec * 1e-9):
            continue
        if types[topic].endswith('CompressedImage'):
            msg = deserialize_message(data, CompressedImage)
            img = decode_compressed(bytes(msg.data))
        else:
            msg = deserialize_message(data, Image)
            img = decode_raw(bytes(msg.data), msg.width, msg.height,
                             msg.step, msg.encoding)
        if topic in args.rotate_180:
            img = cv2.rotate(img, cv2.ROTATE_180)
        tensor, lb = preprocess(img, info.imgsz)
        dets = postprocess(model.infer(tensor), lb, cmap, args.score,
                           args.nms_iou, 50)
        rel = t_bag - first_t
        cam = camera_name(topic)
        seg = segment_of(rel, segments)
        counts[(cam, seg)]['frames'] += 1
        for name in {d.class_name for d in dets}:
            counts[(cam, seg)][f'frames_with_{name}'] += 1
        if not dets:
            rows.append([f'{rel:.2f}', cam, seg, '', '', '', '', '', ''])
        for d in dets:
            rows.append([f'{rel:.2f}', cam, seg, d.class_name,
                         f'{d.score:.3f}', f'{d.x1:.0f}', f'{d.y1:.0f}',
                         f'{d.x2:.0f}', f'{d.y2:.0f}'])
        if dets or not args.only_hits:
            drawn = downscale_to_width(draw_detections(img, dets),
                                       args.image_width)
            cv2.putText(drawn, f'{rel:.1f}s {cam}', (5, 20),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
            cv2.imwrite(os.path.join(args.out, cam, f'{rel:07.2f}.jpg'),
                        drawn)

    with open(os.path.join(args.out, 'detections.csv'), 'w',
              newline='') as f:
        w = csv.writer(f)
        w.writerow(['t_s', 'camera', 'segment', 'class', 'score',
                    'x1', 'y1', 'x2', 'y2'])
        w.writerows(rows)
    lines = [f'bag {args.bag}, model {os.path.basename(args.model)}, '
             f'score >= {args.score}, {args.rate_hz:g} frame/s per camera, '
             f'rotated 180: {args.rotate_180 or "none"}']
    for (cam, seg), c in sorted(counts.items()):
        extra = ', '.join(f'{k[len("frames_with_"):]} {v}'
                          for k, v in sorted(c.items()) if k != 'frames')
        lines.append(f'{cam:6s} {seg:24s} frames {c["frames"]:4d}'
                     + (f'; frames with: {extra}' if extra else ''))
    with open(os.path.join(args.out, 'summary.txt'), 'w') as f:
        f.write('\n'.join(lines) + '\n')
    print('\n'.join(lines))
    return 0


if __name__ == '__main__':
    sys.exit(main())
