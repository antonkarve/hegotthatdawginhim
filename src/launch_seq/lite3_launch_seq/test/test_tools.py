"""T6: the P1 tools read bags and compute the gate metrics."""

import os
import sys

import cv2
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(HERE), 'tools'))

import _common  # noqa: E402
import autolabel  # noqa: E402
import numpy as np  # noqa: E402
import bag_eval  # noqa: E402
from lite3_launch_seq.core import balloon  # noqa: E402
import recolour  # noqa: E402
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


def _phone_frame(i):
    """Make a 1280 x 720 frame with a white sphere at (640 + 20 i, 360)."""
    img = cv2.resize(synth.background(i), (1280, 720))
    return synth.draw_sphere(img, (640 + 20 * i, 360), 60)


def test_video_frames_robot_shape(tmp_path):
    """A 16:9 video is read frame by frame and cropped to 640 x 480."""
    path = str(tmp_path / 'clip.mp4')
    w = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*'mp4v'), 10,
                        (1280, 720))
    for i in range(6):
        w.write(_phone_frame(i))
    w.release()
    got = list(_common.frames(path))
    assert len(got) == 6
    assert all(bgr.shape == (480, 640, 3) for _, bgr in got)
    assert got[-1][0] > got[0][0]
    # 720 high -> crop 960 wide from x 160, then scale by 2/3.
    det = sphere_detect(got[0][1])
    assert det is not None and abs(det.cx - (640 - 160) * 2 / 3) <= 3


def test_robot_frame_shapes():
    """Landscape, portrait and robot-sized frames all end up 640 x 480."""
    for shape in ((720, 1280, 3), (1920, 1080, 3), (480, 640, 3)):
        out = _common.robot_frame(cv2.resize(synth.background(0),
                                             (shape[1], shape[0])))
        assert out.shape == (480, 640, 3)


def test_image_and_folder_sources(tmp_path):
    """A single image and a folder of images are read and reshaped."""
    for i in range(3):
        cv2.imwrite(str(tmp_path / f'{i}.jpg'), _phone_frame(i))
    one = list(_common.frames(str(tmp_path / '0.jpg')))
    many = list(_common.frames(str(tmp_path)))
    assert len(one) == 1 and len(many) == 3
    assert many[2][1].shape == (480, 640, 3)


def sphere_detect(bgr):
    """Run the shipped sphere detector."""
    detect, p = _common.detector(dict(_common.load_params(),
                                      detector_backend='sphere'))
    return detect(bgr, p)


def _write_video(path, frames_bgr):
    h, w = frames_bgr[0].shape[:2]
    out = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*'mp4v'), 10, (w, h))
    for f in frames_bgr:
        out.write(f)
    out.release()


def test_autolabel_ball_and_negative_clips(tmp_path):
    """Ball clip: YOLO boxes on the ball; ball-free clip: empty labels."""
    ball = str(tmp_path / 'red ball.mp4')
    _write_video(ball, [_phone_frame(i) for i in range(6)])
    empty = str(tmp_path / 'hall.mp4')
    _write_video(empty, [cv2.resize(synth.background(i), (1280, 720))
                         for i in range(4)])
    out = str(tmp_path / 'ds')
    detect, p = _common.detector(dict(_common.load_params(),
                                      detector_backend='sphere'))

    s = autolabel.label_clip(ball, out, False, 2, detect, p)
    assert s['clip'] == 'red_ball' and s['kept'] == 3
    assert s['missed_no_detection'] == 0 and s['review_sheets'] == 1
    lab = (tmp_path / 'ds' / 'labels' / 'red_ball' /
           'red_ball_00002.txt').read_text().split()
    assert lab[0] == '0'
    cx, cy, w, h = (float(v) for v in lab[1:])
    # Frame 2: sphere at (680, 360) of 1280 x 720 -> (346.7, 240) of 640 x 480.
    assert abs(cx * 640 - (680 - 160) * 2 / 3) <= 3
    assert abs(cy * 480 - 240) <= 3
    assert abs(w * 640 - 80) <= 6 and abs(h * 480 - 80) <= 6
    assert (tmp_path / 'ds' / 'images' / 'red_ball' /
            'red_ball_00002.jpg').exists()

    s = autolabel.label_clip(empty, out, True, 1, detect, p)
    assert s['kept'] == 4 and s['false_alarms_in_ball_free_clip'] == 0
    assert (tmp_path / 'ds' / 'labels' / 'hall' /
            'hall_00003.txt').read_text() == ''


def test_yolo_line_clips_to_image():
    """A ball at the edge gets a box that stays inside the image."""
    vals = [float(v) for v in autolabel.yolo_line(10, 240, 30, 640, 480)
            .split()[1:]]
    x0 = (vals[0] - vals[2] / 2) * 640
    assert abs(x0) < 1e-6 and abs(vals[2] * 640 - 40) < 1e-6


def test_models_match_checksums():
    """P1Y-A2: every listed model's files match tools/models.yaml."""
    import hashlib
    import yaml
    pkg = os.path.dirname(HERE)
    with open(os.path.join(pkg, 'tools', 'models.yaml'),
              encoding='utf-8') as f:
        listed = yaml.safe_load(f)['models'] or {}
    for name, entry in listed.items():
        for fn, digest in entry['files'].items():
            with open(os.path.join(pkg, 'models', name, fn), 'rb') as f:
                assert hashlib.sha256(f.read()).hexdigest() == digest, \
                    f'{name}/{fn} does not match tools/models.yaml'


def _ball_scene():
    """Draw a blue glowing disc on a grey floor; return it and its box."""
    img = np.full((480, 640, 3), 120, np.uint8)
    cv2.circle(img, (320, 200), 40, (230, 140, 150), -1)
    cv2.circle(img, (320, 200), 15, (250, 235, 240), -1)    # pale core
    box = (320 / 640, 200 / 480, 80 / 640, 80 / 480)
    return img, box


@pytest.mark.parametrize('colour,hue', [('red', 0), ('green', 60),
                                        ('pink', 165), ('yellow', 28)])
def test_recolour_changes_only_the_ball(colour, hue):
    """Y9a: the ball takes the hue; the background stays as it was."""
    img, box = _ball_scene()
    out = recolour.recolour(img, box, colour, np.random.default_rng(0))
    hsv = cv2.cvtColor(out, cv2.COLOR_BGR2HSV)
    h = int(hsv[200, 320 + 28, 0])          # in the ring, outside the core
    assert min(abs(h - hue), 180 - abs(h - hue)) <= 6
    assert hsv[200, 348, 1] > 100            # saturated where the ball was
    assert hsv[200, 320, 1] < hsv[200, 348, 1]   # core stays paler
    assert (out[:, :200] == img[:, :200]).all()
    assert (out[400:] == img[400:]).all()


def test_recolour_white():
    """Y9a: white drops the saturation and keeps the ball bright."""
    img, box = _ball_scene()
    out = recolour.recolour(img, box, 'white', np.random.default_rng(0))
    hsv = cv2.cvtColor(out, cv2.COLOR_BGR2HSV)
    assert hsv[200, 348, 1] < 40
    assert hsv[200, 348, 2] >= cv2.cvtColor(img, cv2.COLOR_BGR2HSV)[200, 348, 2]


def test_recolour_dataset(tmp_path):
    """Y9a: mixed copies for ball clips, one clip per colour when asked."""
    ds = tmp_path / 'ds'
    img, box = _ball_scene()
    for clip, ball in (('ballclip', True), ('heldout', True),
                       ('empty', False)):
        (ds / 'images' / clip).mkdir(parents=True)
        (ds / 'labels' / clip).mkdir(parents=True)
        for i in range(3):
            cv2.imwrite(str(ds / 'images' / clip / f'{clip}_{i}.jpg'), img)
            (ds / 'labels' / clip / f'{clip}_{i}.txt').write_text(
                '0 %f %f %f %f\n' % box if ball else '')
    (ds / 'clips.jsonl').write_text(''.join(
        '{"clip": "%s", "ball": %s}\n' % (c, 'true' if b else 'false')
        for c, b in (('ballclip', 1), ('heldout', 1), ('empty', 0))))
    out = tmp_path / 'out'
    counts = recolour.build(str(ds), str(out), ['red', 'white'], 2,
                            ['heldout'])
    assert counts == {'ballclip__mix': 6, 'heldout__red': 3,
                      'heldout__white': 3}
    assert len(list((out / 'images' / 'empty').glob('*.jpg'))) == 3
    lab = (out / 'labels' / 'heldout__red' / 'heldout_0__red.txt')
    assert lab.read_text().startswith('0 ')
