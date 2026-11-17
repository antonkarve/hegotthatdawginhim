"""
P1 G2: the exported OpenVINO model loads and runs on fixture images.

The model is not in git. Set LITE3_MODEL_DIR, or export it to
models/yolo11n_coco_416_openvino (tools/models.yaml). Without it these tests
skip, and a skipped test does not pass the gate.
"""

import os

import cv2
import pytest

from lite3_perception.core.detection import (
    ClassMap, load_yaml, postprocess, preprocess)
from lite3_perception.core.openvino_model import (
    load_model_info, ModelLoadError, OpenVinoDetector, resolve_model_dir)

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
FIXTURES = os.path.join(PKG, 'test', 'fixtures')
MODEL_DIR = os.environ.get(
    'LITE3_MODEL_DIR',
    os.path.join(PKG, 'models', 'yolo11n_coco_416_openvino'))

needs_model = pytest.mark.skipif(
    not os.path.isdir(MODEL_DIR),
    reason=f'model not found at {MODEL_DIR}: export it with '
           'tools/export_detector.py or set LITE3_MODEL_DIR '
           '(a skip does not pass the P1 gate)')


@pytest.fixture(scope='module')
def model():
    info = load_model_info(MODEL_DIR)
    detector = OpenVinoDetector(info, 'CPU', 2)
    cmap = ClassMap.build(load_yaml(os.path.join(PKG, 'config',
                                                 'classes.yaml')),
                          'yolo11n_coco', info.names)
    return info, detector, cmap


def _detect(model, name):
    info, detector, cmap = model
    img = cv2.imread(os.path.join(FIXTURES, name))
    assert img is not None, name
    tensor, lb = preprocess(img, info.imgsz)
    out = detector.infer(tensor)
    assert out.shape == (1, 4 + len(info.names), 3549)
    return postprocess(out, lb, cmap, 0.35, 0.5, 50)


@needs_model
def test_model_metadata(model):
    info, _, _ = model
    assert info.imgsz == 416
    assert info.names[0] == 'person'
    assert len(info.names) == 80


@needs_model
@pytest.mark.parametrize('name, centre', [
    ('front_snap_0013.jpg', (333, 147)),     # printed survivor beside a QR
    ('front_snap_0016.jpg', (310, 315)),     # printed survivor on a wall
])
def test_printed_survivor_found(model, name, centre):
    dets = _detect(model, name)
    survivors = [d for d in dets if d.class_name == 'survivor']
    assert survivors, f'no survivor in {name}'
    best = survivors[0]
    assert best.score >= 0.5
    assert best.x1 <= centre[0] <= best.x2
    assert best.y1 <= centre[1] <= best.y2


@needs_model
def test_people_in_background_detected(model):
    # Real people outside the arena: the detector fires on them; the P2
    # height check is what rejects them.
    dets = _detect(model, 'front_snap_0024.jpg')
    assert len([d for d in dets if d.class_name == 'survivor']) >= 2


def test_missing_model_dir_reported(tmp_path):
    with pytest.raises(ModelLoadError):
        resolve_model_dir('no_such_model', str(tmp_path))
    with pytest.raises(ModelLoadError):
        resolve_model_dir('', str(tmp_path))


def test_model_dir_without_xml_reported(tmp_path):
    (tmp_path / 'metadata.yaml').write_text('names: {0: person}\nimgsz: 416\n')
    with pytest.raises(ModelLoadError):
        load_model_info(str(tmp_path))


def test_non_square_imgsz_reported(tmp_path):
    (tmp_path / 'm.xml').write_text('<net/>')
    (tmp_path / 'metadata.yaml').write_text(
        'names: {0: person}\nimgsz: [416, 640]\n')
    with pytest.raises(ModelLoadError):
        load_model_info(str(tmp_path))
