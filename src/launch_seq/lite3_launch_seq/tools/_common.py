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

DEFAULT_CONFIG = os.path.join(os.path.dirname(HERE), 'config',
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


def frames(source: str, topic: str = DEFAULT_TOPIC
           ) -> Iterator[Tuple[float, np.ndarray]]:
    """Yield (time_s, bgr) from an image file, a folder of images or a bag."""
    if os.path.isfile(source) and not source.endswith(('.db3', '.mcap')):
        import cv2
        yield 0.0, cv2.imread(source, cv2.IMREAD_COLOR)
        return
    pics = sorted(glob.glob(os.path.join(source, '*.png'))
                  + glob.glob(os.path.join(source, '*.jpg')))
    if pics:
        import cv2
        for i, p in enumerate(pics):
            yield float(i), cv2.imread(p, cv2.IMREAD_COLOR)
        return
    yield from _bag_frames(source, topic)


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
