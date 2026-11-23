"""image_relay's rate settings must equal the detector's (spec 6.7)."""

import os

import yaml

CONFIG = os.path.join(os.path.dirname(os.path.dirname(
    os.path.abspath(__file__))), 'config', 'perception.yaml')
SHARED = ('reduced_rate_cameras', 'side_rate_reduced_hz', 'fallback_camera',
          'fallback_watch_cameras', 'fallback_rate_hz', 'camera_lost_s',
          'camera_startup_s', 'mission_state_topic')


def test_relay_rates_match_detector():
    with open(CONFIG) as f:
        data = yaml.safe_load(f)
    det = data['detector']['ros__parameters']
    relay = data['image_relay']['ros__parameters']
    for key in SHARED:
        assert relay[key] == det[key], key


def test_relay_jpeg_forward_and_reencode():
    import numpy as np
    from sensor_msgs.msg import CompressedImage, Image
    from lite3_perception.core.images import encode_jpeg
    from lite3_perception.nodes.image_relay_node import relay_jpeg
    img = np.full((720, 1280, 3), 100, np.uint8)
    jpeg = CompressedImage(format='jpeg', data=encode_jpeg(img, 90))
    assert relay_jpeg(jpeg, 0, 80) is None                 # forwarded
    small = relay_jpeg(jpeg, 832, 80)
    import cv2
    out = cv2.imdecode(np.frombuffer(small, np.uint8), cv2.IMREAD_COLOR)
    assert out.shape == (468, 832, 3)
    raw = Image(width=1280, height=720, step=1280 * 3, encoding='bgr8',
                data=img.tobytes())
    full = cv2.imdecode(np.frombuffer(relay_jpeg(raw, 0, 80), np.uint8),
                        cv2.IMREAD_COLOR)
    assert full.shape == (720, 1280, 3)
