#!/usr/bin/env python3
r"""
Make an annotation video from a walk bag: left | front | right cameras.

Each frame shows the bag time (seconds from the start of the recording, as
used by truth.yaml, spec section 15), the clock time, and the robot's pose
in `arena` (or `map` if the bag has no arena frame) from /tf and /tf_static,
with its cell. Runs on the dev machine; plays in any H.264 player.

With --model, every frame is run through the detector pipeline (our
preprocess and postprocess, classes.yaml map) and its boxes are drawn: a
review video for a detector model.

Usage (workspace sourced):
  python3 tools/bag_video.py bags/walk_cells_A_<date> \
      --out bags/walk_cells_A_<date>.mp4 [--fps 10] [--height 360] \
      [--start 0] [--end 0] [--model models/<name>_openvino] \
      [--class-map auto] [--score 0.35]
"""

import argparse
import datetime
import sys

import cv2
import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import CompressedImage
from tf2_msgs.msg import TFMessage

from lite3_perception.core.images import decode_compressed, ImageDecodeError
from lite3_perception.core.projection import make_transform
from lite3_perception.core.tf_tree import StaticTree
from lite3_perception.core.video import compose, pose_label, PoseGuard

# (panel, aspect of the camera's images, topics in order of preference)
PANELS = (
    ('left', 16 / 9, ['/bag/cam_left/image_raw/compressed',
                      '/cam_left/image_raw/compressed']),
    ('front', 4 / 3, ['/camera/color/image_raw/compressed']),
    ('right', 16 / 9, ['/bag/cam_right/image_raw/compressed',
                       '/cam_right/image_raw/compressed']),
)


def main() -> int:
    """Write the video; exit 1 if the bag has no camera topics."""
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    parser.add_argument('bag')
    parser.add_argument('--out', required=True, help='output .mp4')
    parser.add_argument('--fps', type=float, default=10.0,
                        help='frames per second of bag time')
    parser.add_argument('--height', type=int, default=360,
                        help='panel height in pixels')
    parser.add_argument('--start', type=float, default=0.0,
                        help='bag seconds to start at')
    parser.add_argument('--end', type=float, default=0.0,
                        help='bag seconds to stop at (0: the end)')
    parser.add_argument('--base-frame', default='base_link')
    parser.add_argument('--max-speed', type=float, default=2.0,
                        help='pose faster than this (m/s) is marked lost '
                        'for the rest of the video (SLAM divergence)')
    parser.add_argument('--cell-pitch', type=float, default=1.02,
                        help='cell pitch for the cell label in arena (m)')
    parser.add_argument('--model', default='',
                        help='OpenVINO model dir: draw its detections')
    parser.add_argument('--class-map', default='auto')
    parser.add_argument('--score', type=float, default=0.35)
    args = parser.parse_args()

    info = rosbag2_py.Info().read_metadata(args.bag, '')
    present = {t.topic_metadata.name: t.message_count
               for t in info.topics_with_message_count}
    topics = {}
    for name, _, candidates in PANELS:
        topic = next((t for t in candidates if present.get(t)), None)
        print(f'{name}: {topic or "none"}')
        if topic:
            topics[topic] = name
    if not topics:
        print('no camera topics in the bag', file=sys.stderr)
        return 1
    bag_start = info.starting_time.nanoseconds / 1e9

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=args.bag,
                                          storage_id=info.storage_identifier),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    reader.set_filter(rosbag2_py.StorageFilter(
        topics=list(topics) + ['/tf', '/tf_static']))

    detect = None
    if args.model:
        import os
        from lite3_perception.core.detection import (
            ClassMap, draw_detections, load_yaml, postprocess, preprocess)
        from lite3_perception.core.openvino_model import (
            load_model_info, OpenVinoDetector)
        pkg = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        info = load_model_info(args.model if os.path.isabs(args.model)
                               else os.path.join(pkg, args.model))
        model = OpenVinoDetector(info, 'CPU', 4)
        cmap = ClassMap.build(load_yaml(os.path.join(pkg, 'config',
                                                     'classes.yaml')),
                              args.class_map, info.names)

        def detect(img):
            tensor, lb = preprocess(img, info.imgsz)
            dets = postprocess(model.infer(tensor), lb, cmap, args.score,
                               0.5, 50)
            return draw_detections(img, dets)

    tree = StaticTree()
    latest = {name: None for name, _, _ in PANELS}   # undecoded bytes
    decoded = {name: None for name, _, _ in PANELS}
    writer, frames = None, 0
    guard = PoseGuard(args.max_speed)
    period = 1.0 / args.fps
    next_t = args.start
    while reader.has_next():
        topic, data, t_ns = reader.read_next()
        t = t_ns / 1e9 - bag_start
        if topic in ('/tf', '/tf_static'):
            for tf in deserialize_message(data, TFMessage).transforms:
                tr, q = tf.transform.translation, tf.transform.rotation
                tree.add(tf.header.frame_id, tf.child_frame_id,
                         make_transform([tr.x, tr.y, tr.z],
                                        [q.x, q.y, q.z, q.w]))
        else:
            latest[topics[topic]] = data
        if args.end and t > args.end:
            break
        while t >= next_t:
            for name in latest:
                if latest[name] is not None:
                    try:
                        msg = deserialize_message(latest[name],
                                                  CompressedImage)
                        decoded[name] = decode_compressed(bytes(msg.data))
                        if detect is not None:
                            decoded[name] = detect(decoded[name])
                    except ImageDecodeError:
                        pass
                    latest[name] = None
            frame = 'arena' if 'arena' in tree.frames() else 'map'
            pose = (tree.lookup(frame, args.base_frame)
                    if args.base_frame in tree.frames() else None)
            clock = datetime.datetime.fromtimestamp(bag_start + next_t)
            if pose is not None:
                guard.update(next_t, pose[0, 3], pose[1, 3])
            where = (pose_label(pose, frame, args.cell_pitch
                                if frame == 'arena' else 0.0)
                     if guard.lost_at is None else
                     f'POSE LOST since {guard.lost_at:.1f} s (SLAM)')
            header = f't {next_t:7.1f} s   {clock:%H:%M:%S}   {where}'
            img = compose([(n, decoded[n], a) for n, a, _ in PANELS], args.height,
                          header)
            if writer is None:
                writer = cv2.VideoWriter(
                    args.out, cv2.VideoWriter_fourcc(*'avc1'), args.fps,
                    (img.shape[1], img.shape[0]))
                if not writer.isOpened():
                    print(f'cannot open {args.out} for writing',
                          file=sys.stderr)
                    return 1
            writer.write(img)
            frames += 1
            next_t += period
    if writer is None:
        print('no frames written', file=sys.stderr)
        return 1
    writer.release()
    if guard.lost_at is not None:
        print(f'pose lost at {guard.lost_at:.1f} s: faster than '
              f'{args.max_speed} m/s')
    print(f'wrote {frames} frames ({frames / args.fps:.0f} s of bag time) '
          f'to {args.out}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
