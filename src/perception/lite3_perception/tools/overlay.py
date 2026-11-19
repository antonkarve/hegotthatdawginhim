#!/usr/bin/env python3
r"""
Draw lidar points on camera images from a bag, to check or tune mounts.

P2 task 7 and H1 (spec 9.1). Uses /tf_static from the bag for the robot's
frames, and extrinsics.yaml for the side cameras (docs/SPEC.md 6.3). Scans
within --accumulate seconds of each image are drawn as they are, so the
robot must be still for the tuning frames.

Export overlays every 2 s:
  python3 tools/overlay.py ~/bags/p2_overlay_<date> --camera front --out /tmp/ov

Tune a side-camera mount interactively (needs a display), then write it:
  python3 tools/overlay.py ~/bags/p2_overlay_<date> --camera left \
      --calibration config/calibration/cam_left.yaml --interactive
  keys: x/X y/Y z/Z move (step), r/R t/T a/A roll/pitch/yaw (step),
        [ ] smaller/larger step, n/p next/previous frame, w write, q quit
"""

import argparse
import os
import sys

import cv2
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import CameraInfo, CompressedImage, Image, PointCloud2
from tf2_msgs.msg import TFMessage
import yaml

from lite3_perception.core.extrinsics import load as load_extrinsics
from lite3_perception.core.extrinsics import static_frames
from lite3_perception.core.images import decode_compressed, decode_raw
from lite3_perception.core.overlay import draw_points
from lite3_perception.core.projection import (
    apply, CameraModel, CameraModelError, make_transform)
from lite3_perception.core.tf_tree import StaticTree
from lite3_perception.nodes.lidar_fusion_node import cloud_xyz

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CAMERAS = {
    'front': ('/camera/color/image_raw', '/camera/color/camera_info',
              'camera_color_optical_frame'),
    'left': ('/cam_left/image_raw', '/cam_left/camera_info',
             'cam_left_optical_frame'),
    'right': ('/cam_right/image_raw', '/cam_right/camera_info',
              'cam_right_optical_frame'),
}


def _open(bag, topics):
    info = rosbag2_py.Info().read_metadata(bag, '')
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag,
                                          storage_id=info.storage_identifier),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    present = {t.name for t in reader.get_all_topics_and_types()}
    reader.set_filter(rosbag2_py.StorageFilter(
        topics=[t for t in topics if t in present]))
    return reader, present


def _stamp(header):
    return header.stamp.sec + header.stamp.nanosec * 1e-9


def _model_from_yaml(path):
    with open(path, encoding='utf-8') as f:
        c = yaml.safe_load(f)
    return CameraModel.from_camera_info(
        c['image_width'], c['image_height'], c['camera_matrix']['data'],
        c['distortion_coefficients']['data'], c['distortion_model'])


def _read(args, image_topic, info_topic):
    """Return (tree, model, cloud frame, first stamp, [(stamp, image, points)])."""
    topics = ['/tf_static', info_topic, args.cloud_topic,
              image_topic, image_topic + '/compressed']
    reader, present = _open(args.bag, topics)
    tree, model, cloud_frame = StaticTree(), None, None
    image_stamps = []
    use_topic = (image_topic + '/compressed'
                 if image_topic + '/compressed' in present else image_topic)
    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic == '/tf_static':
            for tf in deserialize_message(data, TFMessage).transforms:
                t, q = tf.transform.translation, tf.transform.rotation
                tree.add(tf.header.frame_id, tf.child_frame_id,
                         make_transform([t.x, t.y, t.z], [q.x, q.y, q.z, q.w]))
        elif topic == info_topic and model is None and not args.calibration:
            m = deserialize_message(data, CameraInfo)
            try:
                model = CameraModel.from_camera_info(
                    m.width, m.height, list(m.k), list(m.d),
                    m.distortion_model)
            except CameraModelError:
                model = None
        elif topic == use_topic:
            cls = CompressedImage if topic.endswith('compressed') else Image
            image_stamps.append(_stamp(deserialize_message(data, cls).header))
    if args.calibration:
        model = _model_from_yaml(args.calibration)
    if model is None:
        raise SystemExit(f'no usable camera_info on {info_topic}; pass '
                         '--calibration')
    if not image_stamps:
        raise SystemExit(f'no images on {use_topic}')

    if args.times:
        t0 = image_stamps[0]
        wanted = [min(image_stamps, key=lambda s: abs(s - t0 - t))
                  for t in args.times]
    else:
        wanted, nxt = [], image_stamps[0]
        for s in image_stamps:
            if s >= nxt:
                wanted.append(s)
                nxt = s + args.every
    wanted = sorted(set(wanted))[:args.max_frames]

    reader, _ = _open(args.bag, [use_topic, args.cloud_topic])
    images, clouds = {}, []
    lo, hi = wanted[0] - args.accumulate, wanted[-1] + args.accumulate
    for_frames = set(wanted)
    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic == use_topic:
            if topic.endswith('compressed'):
                msg = deserialize_message(data, CompressedImage)
                if _stamp(msg.header) in for_frames:
                    images[_stamp(msg.header)] = decode_compressed(
                        bytes(msg.data))
            else:
                msg = deserialize_message(data, Image)
                if _stamp(msg.header) in for_frames:
                    images[_stamp(msg.header)] = decode_raw(
                        bytes(msg.data), msg.width, msg.height, msg.step,
                        msg.encoding)
        else:
            msg = deserialize_message(data, PointCloud2)
            s = _stamp(msg.header)
            if lo <= s <= hi and any(abs(s - w) <= args.accumulate
                                     for w in wanted):
                clouds.append((s, cloud_xyz(msg)))
                cloud_frame = msg.header.frame_id
    frames = []
    for s in wanted:
        if s not in images:
            continue
        pts = [p for cs, p in clouds if abs(cs - s) <= args.accumulate]
        frames.append((s, images[s], np.vstack(pts) if pts else
                       np.zeros((0, 3), np.float32)))
    return tree, model, cloud_frame, image_stamps[0], frames


def _render(tree, model, optical, cloud_frame, stamp, image, pts, t0, label,
            max_depth):
    t = tree.lookup(optical, cloud_frame)
    if t is None:
        raise SystemExit(f'no static TF from {cloud_frame} to {optical}; '
                         f'frames: {tree.frames()}')
    p = apply(t, pts)
    uv, ok = model.project(p)
    out = draw_points(image, np.where(ok[:, None], uv, np.nan), p[:, 2],
                      max_depth_m=max_depth)
    cv2.putText(out, f'{stamp - t0:6.1f} s  {label}', (10, 28),
                cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
    return out


def _mount_tree(base_tree, parent, mounts):
    tree = base_tree.copy()
    for f in static_frames(parent, mounts):
        tree.add(f.parent, f.child, make_transform(f.translation,
                                                   f.quaternion))
    return tree


def main() -> int:
    """Export or tune overlays; exit 1 on missing data."""
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    parser.add_argument('bag')
    parser.add_argument('--camera', required=True, choices=sorted(CAMERAS))
    parser.add_argument('--calibration',
                        help='camera_info YAML instead of the bag topic')
    parser.add_argument('--extrinsics', default=os.path.join(
        PKG, 'config', 'calibration', 'extrinsics.yaml'))
    parser.add_argument('--cloud-topic', default='/livox/points')
    parser.add_argument('--accumulate', type=float, default=0.5,
                        help='scans within this many seconds of an image')
    parser.add_argument('--every', type=float, default=2.0)
    parser.add_argument('--times', type=float, nargs='+',
                        help='seconds from the first image')
    parser.add_argument('--max-frames', type=int, default=40)
    parser.add_argument('--max-depth', type=float, default=4.0,
                        help='depth (m) of the far end of the colour scale')
    parser.add_argument('--out', help='folder for exported overlays')
    parser.add_argument('--interactive', action='store_true')
    args = parser.parse_args()

    image_topic, info_topic, optical = CAMERAS[args.camera]
    base_tree, model, cloud_frame, t0, frames = _read(args, image_topic,
                                                      info_topic)
    if not frames or cloud_frame is None:
        print('no frames with scans', file=sys.stderr)
        return 1
    parent, mounts = load_extrinsics(args.extrinsics)
    side = next((m for m in mounts if m.optical_frame == optical), None)
    tree = _mount_tree(base_tree, parent, mounts)

    if not args.interactive:
        if not args.out:
            print('give --out or --interactive', file=sys.stderr)
            return 1
        os.makedirs(args.out, exist_ok=True)
        for s, img, pts in frames:
            out = _render(tree, model, optical, cloud_frame, s, img, pts, t0,
                          f'{args.camera}, {pts.shape[0]} points',
                          args.max_depth)
            cv2.imwrite(os.path.join(args.out, f'{args.camera}_{s - t0:06.1f}s.jpg'),
                        out)
        print(f'wrote {len(frames)} overlays to {args.out}')
        return 0

    if side is None:
        print('interactive tuning is for side cameras (extrinsics.yaml)',
              file=sys.stderr)
        return 1
    xyz, rpy = list(side.xyz), list(side.rpy_deg)
    step, idx = 1.0, 0
    keys = {'x': (0, 0.01), 'y': (0, 0.01), 'z': (0, 0.01),
            'r': (1, 1.0), 't': (1, 1.0), 'a': (1, 1.0)}
    axis = {'x': 0, 'y': 1, 'z': 2, 'r': 0, 't': 1, 'a': 2}
    while True:
        cur = [m if m is not side else type(side)(
            side.name, side.frame, side.optical_frame, True, 'overlay',
            tuple(xyz), tuple(rpy)) for m in mounts]
        tree = _mount_tree(base_tree, parent, cur)
        s, img, pts = frames[idx]
        label = (f'xyz {[round(v, 3) for v in xyz]}  rpy '
                 f'{[round(v, 1) for v in rpy]}  step x{step:g}')
        cv2.imshow('overlay', _render(tree, model, optical, cloud_frame, s,
                                      img, pts, t0, label, args.max_depth))
        k = cv2.waitKey(0) & 0xFF
        ch = chr(k) if k < 128 else ''
        if ch == 'q':
            break
        if ch in ('n', 'p'):
            idx = (idx + (1 if ch == 'n' else -1)) % len(frames)
        elif ch in ('[', ']'):
            step = step / 2 if ch == '[' else step * 2
        elif ch.lower() in keys:
            group, unit = keys[ch.lower()]
            sign = -1 if ch.isupper() else 1
            target = xyz if group == 0 else rpy
            target[axis[ch.lower()]] += sign * unit * step
        elif ch == 'w':
            with open(args.extrinsics, encoding='utf-8') as f:
                text = yaml.safe_load(f)
            cam = text['cameras'][side.name]
            cam.update(measured=True, source='overlay',
                       xyz=[round(v, 4) for v in xyz],
                       rpy_deg=[round(v, 2) for v in rpy])
            with open(args.extrinsics, 'w', encoding='utf-8') as f:
                yaml.safe_dump(text, f, sort_keys=False,
                               default_flow_style=None)
            print(f'wrote {side.name}: xyz {cam["xyz"]} rpy {cam["rpy_deg"]} '
                  f'to {args.extrinsics} (comments in the file are lost; '
                  'restore them from git)')
    cv2.destroyAllWindows()
    return 0


if __name__ == '__main__':
    sys.exit(main())
