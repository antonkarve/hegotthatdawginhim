"""Shared helpers for the launch_seq tools: config and frame sources."""

import glob
import os
import sys
from typing import Callable, Iterator, Tuple

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))

from lite3_launch_seq.core import balloon, images, sphere  # noqa: E402

PKG_DIR = os.path.dirname(HERE)
DEFAULT_CONFIG = os.path.join(PKG_DIR, 'config',
                              'launch_seq.yaml')
DEFAULT_TOPIC = '/camera/color/image_raw/compressed'


def load_params(path: str = DEFAULT_CONFIG) -> dict:
    """Return align_node's ros__parameters from a config file."""
    with open(path, 'r', encoding='utf-8') as f:
        return yaml.safe_load(f)['align_node']['ros__parameters']


def balloon_params(cfg: dict, **over) -> balloon.BalloonParams:
    """Build detector parameters from config, with overrides."""
    b = dict(cfg['balloon'])
    b.update(over)
    return balloon.BalloonParams.from_flat(b.pop('hue_ranges'), **b)


def detector(cfg: dict) -> Tuple[Callable, object]:
    """Detect function and parameters for config's detector_backend."""
    if cfg['detector_backend'] == 'sphere':
        p = sphere.SphereParams(**cfg['sphere'])
        p.validate()
        return sphere.detect, p
    return balloon.detect, balloon_params(cfg)


IMAGE_EXT = ('.png', '.jpg', '.jpeg')
VIDEO_EXT = ('.mp4', '.mov', '.avi', '.mkv', '.m4v')
ROBOT_W, ROBOT_H = 640, 480     # front colour camera (docs/SPEC.md 3)


def robot_frame(bgr: np.ndarray) -> np.ndarray:
    """
    Centre-crop to 4:3 and scale to 640 x 480, like the robot camera.

    Phone and laptop footage is often 16:9 or portrait; robot frames are
    returned unchanged.
    """
    import cv2
    h, w = bgr.shape[:2]
    if (w, h) == (ROBOT_W, ROBOT_H):
        return bgr
    if w * 3 > h * 4:
        cw = h * 4 // 3
        x0 = (w - cw) // 2
        bgr = bgr[:, x0:x0 + cw]
    else:
        ch = w * 3 // 4
        y0 = (h - ch) // 2
        bgr = bgr[y0:y0 + ch]
    return cv2.resize(bgr, (ROBOT_W, ROBOT_H), interpolation=cv2.INTER_AREA)


def frames(source: str, topic: str = DEFAULT_TOPIC
           ) -> Iterator[Tuple[float, np.ndarray]]:
    """
    Yield (time_s, bgr) at 640 x 480 from an image, a video, a bag or a folder.

    A folder yields its images in name order, one second apart.
    """
    import cv2
    low = source.lower()
    if os.path.isfile(source) and low.endswith(VIDEO_EXT):
        cap = cv2.VideoCapture(source)
        if not cap.isOpened():
            raise SystemExit(f'cannot open video {source}')
        # Position timestamps are unreliable for some containers; use the
        # frame index and rate instead.
        fps = cap.get(cv2.CAP_PROP_FPS) or 30.0
        try:
            i = 0
            while True:
                ok, bgr = cap.read()
                if not ok:
                    break
                yield i / fps, robot_frame(bgr)
                i += 1
        finally:
            cap.release()
        return
    if os.path.isfile(source) and low.endswith(IMAGE_EXT):
        bgr = cv2.imread(source, cv2.IMREAD_COLOR)
        if bgr is None:
            raise SystemExit(f'cannot read image {source}')
        yield 0.0, robot_frame(bgr)
        return
    if os.path.isdir(source) and not _is_bag(source):
        pics = sorted(p for p in glob.glob(os.path.join(source, '*'))
                      if p.lower().endswith(IMAGE_EXT))
        for i, p in enumerate(pics):
            bgr = cv2.imread(p, cv2.IMREAD_COLOR)
            if bgr is not None:
                yield float(i), robot_frame(bgr)
        return
    yield from _bag_frames(source, topic)


def _is_bag(path: str) -> bool:
    return os.path.isfile(os.path.join(path, 'metadata.yaml'))


def _bag_frames(path: str, topic: str):
    from rclpy.serialization import deserialize_message
    import rosbag2_py
    from rosidl_runtime_py.utilities import get_message
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path, storage_id=''),
                rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    if topic not in types:
        raise SystemExit(f'{topic} not in bag; topics: {sorted(types)}')
    reader.set_filter(rosbag2_py.StorageFilter(topics=[topic]))
    msg_type = get_message(types[topic])
    while reader.has_next():
        _, data, t_ns = reader.read_next()
        msg = deserialize_message(data, msg_type)
        if hasattr(msg, 'format'):
            bgr = images.decode_compressed(bytes(msg.data))
        else:
            bgr = images.decode_raw(bytes(msg.data), msg.width, msg.height,
                                    msg.step, msg.encoding)
        yield t_ns * 1e-9, bgr
