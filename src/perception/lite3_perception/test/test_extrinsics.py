"""P2 task 7: side-camera mounts from extrinsics.yaml (docs/SPEC.md 6.3)."""

import copy
import math
import os

import numpy as np
import pytest
import yaml

from lite3_perception.core.extrinsics import (
    ExtrinsicsError, load, OPTICAL_IN_MOUNT, parse, static_frames,
    update_mount_text)
from lite3_perception.core.projection import (
    matrix_quaternion, quaternion_matrix, rpy_matrix)

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SHIPPED = os.path.join(PKG, 'config', 'calibration', 'extrinsics.yaml')

MEASURED = {
    'parent_frame': 'base_link',
    'cameras': {
        'left': {'frame': 'cam_left', 'optical_frame': 'cam_left_optical_frame',
                 'measured': True, 'source': 'tape',
                 'xyz': [0.1, 0.12, 0.05], 'rpy_deg': [0.0, 10.0, 90.0]},
        'right': {'frame': 'cam_right',
                  'optical_frame': 'cam_right_optical_frame',
                  'measured': False, 'source': 'none',
                  'xyz': [0.0, 0.0, 0.0], 'rpy_deg': [0.0, 0.0, 0.0]},
    },
}


def test_shipped_file_publishes_only_measured_cameras():
    parent, mounts = load(SHIPPED)
    assert parent == 'base_link'
    assert {m.name for m in mounts} == {'left', 'right'}
    assert {m.frame for m in mounts} == {'cam_left', 'cam_right'}
    frames = static_frames(parent, mounts)
    measured = [m for m in mounts if m.measured]
    assert len(frames) == 2 * len(measured)
    # Each measured side camera's lens points to its own side.
    by_child = {f.child: f for f in frames}
    for m in measured:
        lens = quaternion_matrix(*by_child[m.frame].quaternion) @ [1.0, 0, 0]
        assert lens[1] * (1 if m.name == 'left' else -1) > 0.9


def test_measured_camera_gives_mount_and_optical_frames():
    parent, mounts = parse(MEASURED)
    frames = static_frames(parent, mounts)
    assert [(f.parent, f.child) for f in frames] == [
        ('base_link', 'cam_left'), ('cam_left', 'cam_left_optical_frame')]
    assert frames[0].translation == pytest.approx((0.1, 0.12, 0.05))
    mount = quaternion_matrix(*frames[0].quaternion)
    optical = mount @ quaternion_matrix(*frames[1].quaternion)
    # Yaw +90 and pitch +10: the lens (optical z) points left and down.
    lens = optical @ [0.0, 0.0, 1.0]
    assert lens == pytest.approx(
        [0.0, math.cos(math.radians(10)), -math.sin(math.radians(10))],
        abs=1e-9)
    # Optical x (image right) points forwards for a left-facing camera.
    assert (optical @ [1.0, 0.0, 0.0])[0] == pytest.approx(1.0, abs=1e-9)
    # Optical y (image down) points mostly down.
    assert (optical @ [0.0, 1.0, 0.0])[2] < -0.9


@pytest.mark.parametrize('rpy', [(0, 0, 0), (10, -20, 135), (179, 5, -90),
                                 (0, 89, 0)])
def test_matrix_quaternion_round_trip(rpy):
    r = rpy_matrix(*(math.radians(a) for a in rpy))
    assert quaternion_matrix(*matrix_quaternion(r)) == pytest.approx(r,
                                                                     abs=1e-9)
    assert quaternion_matrix(*matrix_quaternion(OPTICAL_IN_MOUNT)) == \
        pytest.approx(OPTICAL_IN_MOUNT, abs=1e-12)


def _bad(fn):
    cfg = copy.deepcopy(MEASURED)
    fn(cfg)
    return cfg


@pytest.mark.parametrize('cfg', [
    _bad(lambda c: c.pop('parent_frame')),
    _bad(lambda c: c.update(parent_frame='')),
    _bad(lambda c: c.update(cameras={})),
    _bad(lambda c: c['cameras']['left'].pop('source')),
    _bad(lambda c: c['cameras']['left'].update(measured='yes')),
    _bad(lambda c: c['cameras']['left'].update(xyz=[0.1, 0.2])),
    _bad(lambda c: c['cameras']['left'].update(rpy_deg=[0, float('nan'), 0])),
    _bad(lambda c: c['cameras']['left'].update(frame=3)),
    [],
])
def test_invalid_extrinsics_rejected(cfg):
    with pytest.raises(ExtrinsicsError):
        parse(cfg)


def test_unmeasured_values_are_ignored():
    cfg = _bad(lambda c: c['cameras']['right'].update(xyz='unknown'))
    _, mounts = parse(cfg)
    assert np.allclose(mounts[1].xyz, 0.0)


def test_missing_file_rejected(tmp_path):
    with pytest.raises(ExtrinsicsError):
        load(str(tmp_path / 'none.yaml'))


def test_update_mount_text_keeps_comments_and_other_camera():
    with open(SHIPPED, encoding='utf-8') as f:
        text = f.read()
    out = update_mount_text(text, 'right', (0.01, -0.1, 0.07),
                            (1.5, -5.0, -91.0), 'overlay fit: test')
    assert [ln for ln in text.splitlines() if ln.startswith('#')] == \
        [ln for ln in out.splitlines() if ln.startswith('#')]
    parent, mounts = parse(yaml.safe_load(out))
    left_before = {m.name: m for m in parse(yaml.safe_load(text))[1]}['left']
    by_name = {m.name: m for m in mounts}
    assert by_name['left'] == left_before
    right = by_name['right']
    assert right.measured and right.source == 'overlay fit: test'
    assert right.xyz == pytest.approx((0.01, -0.1, 0.07))
    assert right.rpy_deg == pytest.approx((1.5, -5.0, -91.0))


def test_update_mount_text_unknown_camera():
    with open(SHIPPED, encoding='utf-8') as f:
        text = f.read()
    with pytest.raises(ExtrinsicsError):
        update_mount_text(text, 'rear', (0, 0, 0), (0, 0, 0), 'x')
