"""T6: the P1 tools read bags and compute the gate metrics."""

import os
import sys

import cv2
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(HERE), 'tools'))

import _common  # noqa: E402
import bag_eval  # noqa: E402
from lite3_launch_seq.core import balloon  # noqa: E402
import synth  # noqa: E402


def _write_bag(path, n):
    rosbag2_py = pytest.importorskip('rosbag2_py')
    from rclpy.serialization import serialize_message
    from sensor_msgs.msg import CompressedImage
    w = rosbag2_py.SequentialWriter()
    w.open(rosbag2_py.StorageOptions(uri=path, storage_id='sqlite3'),
           rosbag2_py.ConverterOptions('cdr', 'cdr'))
    w.create_topic(rosbag2_py.TopicMetadata(
        name=_common.DEFAULT_TOPIC, type='sensor_msgs/msg/CompressedImage',
        serialization_format='cdr'))
    for i in range(n):
        msg = CompressedImage()
        msg.format = 'jpeg'
        img = synth.scene((200 + 30 * i, 240), 25, seed=i)
        msg.data = cv2.imencode('.jpg', img)[1].tobytes()
        w.write(_common.DEFAULT_TOPIC, serialize_message(msg),
                int((1.0 + 0.1 * i) * 1e9))
    del w


def test_frames_from_bag(tmp_path):
    """Frames come out of a compressed-image bag in order and decode."""
    bag = str(tmp_path / 'bag')
    _write_bag(bag, 5)
    got = list(_common.frames(bag))
    assert [round(t, 3) for t, _ in got] == [1.0, 1.1, 1.2, 1.3, 1.4]
    p = _common.balloon_params(_common.load_params())
    for i, (_, bgr) in enumerate(got):
        det = balloon.detect(bgr, p)
        assert det is not None and abs(det.cx - (200 + 30 * i)) <= 3


def test_score():
    """Detect rate, false rate and median error from labels."""
    d = balloon.Detection(cx=100, cy=100, radius=5, area=80,
                          circularity=1, solidity=1, confidence=1)
    rows = [(0.0, d), (1.0, None), (2.0, d), (3.0, None), (4.0, d)]
    labels = {0.0: (103.0, 104.0), 1.0: (50.0, 50.0), 2.0: (100.0, 100.0),
              3.0: None, 4.0: None}
    m = bag_eval.score(rows, labels)
    assert m['labelled_with_balloon'] == 3 and m['labelled_without'] == 2
    assert m['detect_rate'] == pytest.approx(2 / 3)
    assert m['false_rate'] == pytest.approx(0.5)
    assert m['median_err_px'] == pytest.approx(2.5)
