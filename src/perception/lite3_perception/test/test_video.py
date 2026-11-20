"""Tests for core/video.py."""

import math

import numpy as np

from lite3_perception.core.projection import make_transform
from lite3_perception.core.video import (
    compose, HEADER_PX, pose_label, PoseGuard)


def test_compose_fixed_size_whatever_the_images():
    side = np.full((720, 1280, 3), 200, np.uint8)
    front = np.full((480, 640), 100, np.uint8)       # mono is accepted
    full = compose([('left', side, 16 / 9), ('front', front, 4 / 3),
                    ('right', side, 16 / 9)], 360, 't 12.3 s')
    empty = compose([('left', None, 16 / 9), ('front', None, 4 / 3),
                     ('right', None, 16 / 9)], 360, 't 0.0 s')
    assert full.shape == empty.shape == (HEADER_PX + 360, 1760, 3)
    assert full[HEADER_PX + 100, 300].tolist() == [200, 200, 200]
    assert full[HEADER_PX + 100, 900].tolist() == [100, 100, 100]
    assert empty[HEADER_PX + 100, 300].tolist() == [60, 60, 60]


def test_compose_letterboxes_other_aspect():
    tall = np.full((400, 100, 3), 255, np.uint8)
    out = compose([('a', tall, 1.0)], 200, 'x')
    row = out[HEADER_PX + 100]
    assert row[100].tolist() == [255, 255, 255]       # centred image
    assert row[5].tolist() == [60, 60, 60]            # grey padding


def test_compose_even_dimensions():
    img = np.zeros((101, 151, 3), np.uint8)
    out = compose([('a', img, 151 / 101)], 101, 'x')
    assert out.shape[0] % 2 == 0 and out.shape[1] % 2 == 0


def test_pose_label_cell_and_yaw():
    s = math.sqrt(0.5)
    t = make_transform([1.10, -0.40, 0.0], [0.0, 0.0, s, s])    # yaw 90
    text = pose_label(t, 'arena', 1.02)
    assert 'x  1.10 y -0.40' in text
    assert 'yaw   90' in text
    assert 'cell (1, 0)' in text
    assert pose_label(None, 'arena', 1.02) == 'no arena pose'
    assert 'cell' not in pose_label(t, 'map', 0.0)


def test_pose_guard_latches_on_jump():
    g = PoseGuard(max_speed_mps=2.0)
    assert g.update(0.0, 0.0, 0.0)
    assert g.update(1.0, 1.0, 0.5)          # 1.1 m/s
    assert not g.update(1.1, 20.0, 0.5)     # jump
    assert g.lost_at == 1.1
    assert not g.update(2.0, 1.2, 0.5)      # stays lost
