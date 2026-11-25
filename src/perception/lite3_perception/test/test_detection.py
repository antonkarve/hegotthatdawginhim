"""P1 G1 and G6: class mapping, pre/post-processing and frame scheduling."""

import os
import threading

import numpy as np
import pytest

from lite3_perception.core.detection import (
    ClassMap, DebugImageGate, DetectionConfigError, LatestSlots, letterbox,
    load_yaml, nms, postprocess, preprocess, RateGate)

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CLASSES_YAML = os.path.join(PKG, 'config', 'classes.yaml')

NAMES = {0: 'person', 1: 'bicycle', 2: 'car', 3: 'chair'}
CONFIG = {
    'our_classes': ['survivor', 'qr_code', 'curtain', 'stairs',
                    'uneven_terrain'],
    'class_maps': {'test': {'person': 'survivor'},
                   'two': {'person': 'survivor', 'bicycle': 'survivor',
                           'car': 'stairs'}},
}


def _map(key='test'):
    return ClassMap.build(CONFIG, key, NAMES)


def _output(anchors, nc=4, n=20):
    """Raw YOLO output (1, 4 + nc, n); anchors: (cx, cy, w, h, cls, score)."""
    out = np.zeros((1, 4 + nc, n), dtype=np.float32)
    for j, (cx, cy, w, h, cls, score) in enumerate(anchors):
        out[0, :4, j] = (cx, cy, w, h)
        out[0, 4 + cls, j] = score
    return out


def _lb(size=416, w=416, h=416):
    return letterbox(np.zeros((h, w, 3), dtype=np.uint8), size)[1]


# ------------------------------------------------------------ class map


def test_shipped_classes_yaml_maps_coco_person():
    coco = {i: f'c{i}' for i in range(80)}
    coco[0] = 'person'
    cmap = ClassMap.build(load_yaml(CLASSES_YAML), 'yolo11n_coco', coco)
    assert cmap.lookup(0) == 'survivor'
    assert cmap.lookup(56) is None
    assert cmap.num_model_classes == 80


def test_class_map_lookup_and_mask():
    cmap = _map('two')
    assert cmap.lookup(0) == 'survivor'
    assert cmap.lookup(1) == 'survivor'
    assert cmap.lookup(2) == 'stairs'
    assert cmap.lookup(3) is None
    assert cmap.mapped.tolist() == [True, True, True, False]


@pytest.mark.parametrize('config, key', [
    (CONFIG, 'missing'),
    ({**CONFIG, 'class_maps': {'x': {'person': 'toy_furniture'}}}, 'x'),
    ({**CONFIG, 'class_maps': {'x': {'persn': 'survivor'}}}, 'x'),
    ({**CONFIG, 'class_maps': {'x': {}}}, 'x'),
    ({'class_maps': CONFIG['class_maps']}, 'test'),
])
def test_bad_class_maps_rejected(config, key):
    with pytest.raises(DetectionConfigError):
        ClassMap.build(config, key, NAMES)


# ------------------------------------------------------------ letterbox


@pytest.mark.parametrize('w, h, scale, pad_x, pad_y', [
    (640, 480, 0.65, 0, 52),
    (1280, 720, 0.325, 0, 91),
    (480, 640, 0.65, 52, 0),
    (416, 416, 1.0, 0, 0),
])
def test_letterbox_geometry(w, h, scale, pad_x, pad_y):
    img = np.full((h, w, 3), 200, dtype=np.uint8)
    out, lb = letterbox(img, 416)
    assert out.shape == (416, 416, 3)
    assert lb.scale == pytest.approx(scale)
    assert (lb.pad_x, lb.pad_y) == (pad_x, pad_y)
    assert (lb.src_width, lb.src_height) == (w, h)
    if pad_y:
        assert (out[pad_y - 1, :, :] == 114).all()
        assert (out[pad_y, :, :] == 200).all()


def test_preprocess_tensor():
    img = np.zeros((480, 640, 3), dtype=np.uint8)
    img[:, :, 2] = 255                         # pure red in BGR
    tensor, _ = preprocess(img, 416)
    assert tensor.shape == (1, 3, 416, 416)
    assert tensor.dtype == np.float32
    assert tensor.flags['C_CONTIGUOUS']
    assert tensor[0, 0, 208, 208] == pytest.approx(1.0)   # R channel first
    assert tensor[0, 2, 208, 208] == pytest.approx(0.0)
    assert tensor[0, 0, 0, 0] == pytest.approx(114 / 255)  # padding


# ------------------------------------------------------------ postprocess


def test_threshold_and_unmapped_dropped():
    out = _output([
        (100, 100, 40, 80, 0, 0.9),     # person, kept
        (300, 100, 40, 80, 0, 0.2),     # person, below threshold
        (200, 300, 40, 40, 3, 0.95),    # chair, unmapped
    ])
    dets = postprocess(out, _lb(), _map(), 0.35, 0.5, 50)
    assert len(dets) == 1
    d = dets[0]
    assert d.class_name == 'survivor'
    assert d.score == pytest.approx(0.9)
    assert (d.x1, d.y1, d.x2, d.y2) == pytest.approx((80, 60, 120, 140))


def test_best_class_decides():
    # The anchor's best class is the unmapped chair, so it is dropped even
    # though its person score is above the threshold (as in Ultralytics).
    out = _output([(100, 100, 40, 80, 3, 0.9)])
    out[0, 4 + 0, 0] = 0.6
    assert postprocess(out, _lb(), _map(), 0.35, 0.5, 50) == []


def test_nms_within_class_not_across():
    out = _output([
        (100, 100, 40, 80, 0, 0.9),
        (102, 101, 40, 80, 0, 0.8),     # overlaps the first: suppressed
        (101, 100, 40, 80, 2, 0.7),     # car -> stairs: different class
        (300, 300, 40, 80, 0, 0.6),     # separate person
    ])
    dets = postprocess(out, _lb(), _map('two'), 0.35, 0.5, 50)
    assert [(d.class_name, round(d.score, 2)) for d in dets] == [
        ('survivor', 0.9), ('stairs', 0.7), ('survivor', 0.6)]


def test_model_classes_mapped_together_suppress_each_other():
    out = _output([
        (100, 100, 40, 80, 0, 0.9),     # person
        (101, 100, 40, 80, 1, 0.8),     # bicycle, also survivor
    ])
    dets = postprocess(out, _lb(), _map('two'), 0.35, 0.5, 50)
    assert len(dets) == 1 and dets[0].score == pytest.approx(0.9)


def test_boxes_unletterboxed_to_source_pixels():
    # 1280 x 720 source: scale 0.325, pad_y 91.
    lb = _lb(w=1280, h=720)
    src = (400.0, 200.0, 600.0, 500.0)               # x1 y1 x2 y2
    cx = (src[0] + src[2]) / 2 * lb.scale + lb.pad_x
    cy = (src[1] + src[3]) / 2 * lb.scale + lb.pad_y
    w = (src[2] - src[0]) * lb.scale
    h = (src[3] - src[1]) * lb.scale
    out = _output([(cx, cy, w, h, 0, 0.9)])
    (d,) = postprocess(out, lb, _map(), 0.35, 0.5, 50)
    assert (d.x1, d.y1, d.x2, d.y2) == pytest.approx(src, abs=1e-3)
    assert d.center == pytest.approx((500, 350), abs=1e-3)
    assert d.size == pytest.approx((200, 300), abs=1e-3)


def test_boxes_clipped_to_image():
    lb = _lb(w=640, h=480)                           # pad_y 52
    out = _output([(5, 60, 30, 30, 0, 0.9)])         # spills into padding
    (d,) = postprocess(out, lb, _map(), 0.35, 0.5, 50)
    assert d.x1 == 0.0 and d.y1 == 0.0
    assert d.x2 > 0 and d.y2 > 0


def test_box_entirely_in_padding_dropped():
    lb = _lb(w=640, h=480)                           # rows 0-51 are padding
    out = _output([(200, 20, 30, 20, 0, 0.9)])
    assert postprocess(out, lb, _map(), 0.35, 0.5, 50) == []


def test_max_detections_keeps_best():
    anchors = [(20 + 40 * i, 200, 20, 20, 0, 0.4 + 0.05 * i)
               for i in range(8)]
    dets = postprocess(_output(anchors), _lb(), _map(), 0.35, 0.5, 3)
    assert [round(d.score, 2) for d in dets] == [0.75, 0.7, 0.65]


def test_output_shape_checked():
    with pytest.raises(DetectionConfigError):
        postprocess(np.zeros((84, 20), np.float32), _lb(), _map(),
                    0.35, 0.5, 50)
    with pytest.raises(DetectionConfigError):
        postprocess(np.zeros((1, 84, 20), np.float32), _lb(), _map(),
                    0.35, 0.5, 50)                    # 80 classes vs 4


def test_nms_basic():
    boxes = np.array([[0, 0, 10, 10], [1, 1, 11, 11], [20, 20, 30, 30]],
                     dtype=np.float32)
    scores = np.array([0.5, 0.9, 0.7], dtype=np.float32)
    assert nms(boxes, scores, 0.5) == [1, 2]
    assert sorted(nms(boxes, scores, 0.99)) == [0, 1, 2]


# ------------------------------------------------------------ RateGate


def _accepted_rate(gate, source_hz, duration=60.0, jitter=0.0, seed=1):
    rng = np.random.default_rng(seed)
    n = int(duration * source_hz)
    stamps = np.arange(n) / source_hz
    if jitter:
        stamps = stamps + rng.uniform(-jitter, jitter, n)
    accepted = [s for s in stamps if gate.offer(float(s))]
    return (len(accepted) - 1) / (accepted[-1] - accepted[0])


@pytest.mark.parametrize('source_hz, target_hz', [
    (23.5, 10.0), (30.0, 3.0), (30.0, 1.0), (23.5, 8.0)])
def test_rate_gate_hits_target(source_hz, target_hz):
    rate = _accepted_rate(RateGate(target_hz), source_hz)
    assert rate == pytest.approx(target_hz, rel=0.02)


def test_rate_gate_with_jitter():
    rate = _accepted_rate(RateGate(10.0), 23.5, jitter=0.005)
    assert rate == pytest.approx(10.0, rel=0.02)


def test_rate_gate_slower_source_passes_everything():
    gate = RateGate(10.0)
    stamps = [i * 0.5 for i in range(20)]
    assert all(gate.offer(s) for s in stamps)


def test_rate_gate_restarts_after_gap():
    gate = RateGate(10.0)
    for i in range(10):
        gate.offer(i / 30.0)
    assert gate.offer(100.0)                 # long gap: accepted at once
    assert not gate.offer(100.05)            # then back on schedule
    assert gate.offer(100.1)


def test_rate_gate_resets_on_backwards_stamp():
    gate = RateGate(10.0)
    assert gate.offer(50.0)
    assert not gate.offer(50.05)
    assert gate.offer(1.0)                   # bag looped
    assert not gate.offer(1.05)
    assert gate.offer(1.1)


def test_rate_gate_set_rate():
    gate = RateGate(3.0)
    rate = _accepted_rate(gate, 30.0, duration=30.0)
    assert rate == pytest.approx(3.0, rel=0.02)
    gate.set_rate(1.0)
    assert gate.rate_hz == pytest.approx(1.0)
    stamps = [30.0 + i / 30.0 for i in range(900)]
    accepted = [s for s in stamps if gate.offer(s)]
    rate = (len(accepted) - 1) / (accepted[-1] - accepted[0])
    assert rate == pytest.approx(1.0, rel=0.02)


def test_rate_gate_zero_accepts_nothing():
    gate = RateGate(0.0)
    assert not any(gate.offer(i / 30.0) for i in range(100))


# ------------------------------------------------------------ LatestSlots


def test_slots_newest_wins_and_oldest_first():
    slots = LatestSlots()
    slots.put('left', 1.0, 'L1')
    slots.put('front', 2.0, 'F2')
    slots.put('left', 3.0, 'L3')               # replaces L1
    assert slots.replaced == {'left': 1}
    assert slots.take(0) == ('front', 'F2')    # oldest stamp first
    assert slots.take(0) == ('left', 'L3')
    assert slots.take(0) is None


def test_slots_close_wakes_consumer():
    slots = LatestSlots()
    result = []
    t = threading.Thread(target=lambda: result.append(slots.take(5.0)))
    t.start()
    slots.close()
    t.join(1.0)
    assert not t.is_alive() and result == [None]


def test_class_map_auto_picks_the_fitting_map():
    from lite3_perception.core.detection import ClassMap, DetectionConfigError
    config = {'our_classes': ['survivor', 'qr_code'],
              'class_maps': {'coco': {'person': 'survivor'},
                             'ours': {'survivor': 'survivor',
                                      'qr_code': 'qr_code'}}}
    coco = ClassMap.build(config, 'auto', {0: 'person', 1: 'bicycle'})
    assert coco.lookup(0) == 'survivor' and coco.lookup(1) is None
    ours = ClassMap.build(config, 'auto', {0: 'survivor', 1: 'qr_code'})
    assert ours.lookup(1) == 'qr_code'
    import pytest
    with pytest.raises(DetectionConfigError, match='auto'):
        ClassMap.build(config, 'auto', {0: 'cat'})


def test_shipped_classes_auto_picks_p8b_for_a_slots_model():
    """P8's map also fits the P8b model; auto must take P8b's (slots kept)."""
    config = load_yaml(CLASSES_YAML)
    five = ['survivor', 'qr_code', 'curtain', 'stairs', 'uneven_terrain']
    p8b = ClassMap.build(config, 'auto', dict(enumerate(five + ['slots'])))
    assert p8b.lookup(5) == 'slots'
    p8 = ClassMap.build(config, 'auto', dict(enumerate(five)))
    assert p8.lookup(4) == 'uneven_terrain'
    assert p8.num_model_classes == 5


def test_debug_gate_needs_a_subscriber():
    """No viewer: nothing is built, and the schedule does not advance."""
    gate = DebugImageGate(1.0)
    assert not any(gate.want(t / 30.0, 0) for t in range(90))
    assert gate.want(3.0, 1)


def test_debug_gate_rate():
    """With a viewer, 1 Hz in stamp time from a 30 Hz stream."""
    gate = DebugImageGate(1.0)
    sent = [t / 30.0 for t in range(300) if gate.want(t / 30.0, 2)]
    assert len(sent) == 10
    assert all(b - a >= 1.0 - 1e-6 for a, b in zip(sent, sent[1:]))


def test_debug_gate_unthrottled():
    """rate_hz <= 0 sends one per processed frame, as before."""
    gate = DebugImageGate(0.0)
    assert all(gate.want(t / 30.0, 1) for t in range(30))
    assert not gate.want(2.0, 0)
