"""Tests for core/labels.py."""

from lite3_perception.core.labels import (
    confusion, from_box_2d, from_yolo_lines, iou, Label, terrain_relabel,
    to_yolo_lines)
import pytest

CLASSES = ['survivor', 'qr_code', 'curtain', 'stairs', 'uneven_terrain']


def test_box_2d_is_ymin_xmin_ymax_xmax_per_mille():
    lab = from_box_2d('qr_code', [100, 200, 300, 600])
    assert (lab.cx, lab.cy) == pytest.approx((0.4, 0.2))
    assert (lab.w, lab.h) == pytest.approx((0.4, 0.2))


def test_box_2d_clamped_ordered_and_tiny_dropped():
    lab = from_box_2d('survivor', [-50, 900, 400, 1200])
    assert lab.corners() == pytest.approx((0.9, 0.0, 1.0, 0.4))
    swapped = from_box_2d('survivor', [400, 600, 100, 200])
    assert swapped.corners() == pytest.approx((0.2, 0.1, 0.6, 0.4))
    assert from_box_2d('qr_code', [100, 100, 102, 300]) is None
    assert from_box_2d('qr_code', [1, 2, 3]) is None
    assert from_box_2d('qr_code', [1, 'a', 3, 4]) is None


def test_yolo_round_trip_and_unknown_class_dropped():
    labels = [Label('stairs', 0.5, 0.5, 0.2, 0.4),
              Label('person', 0.1, 0.1, 0.1, 0.1)]
    lines = to_yolo_lines(labels, CLASSES)
    assert lines == ['3 0.500000 0.500000 0.200000 0.400000']
    back = from_yolo_lines(lines + ['bad line', '9 0 0 1 1'], CLASSES)
    assert back == [labels[0]]


def test_iou():
    a = Label('survivor', 0.5, 0.5, 0.2, 0.2)
    assert iou(a, a) == pytest.approx(1.0)
    assert iou(a, Label('survivor', 0.6, 0.5, 0.2, 0.2)) == \
        pytest.approx(1 / 3)
    assert iou(a, Label('survivor', 0.9, 0.9, 0.1, 0.1)) == 0.0


def test_evaluate_ap_recall_precision():
    from lite3_perception.core.labels import evaluate
    a = Label('survivor', 0.2, 0.2, 0.1, 0.1)
    b = Label('survivor', 0.7, 0.7, 0.1, 0.1)
    q = Label('qr_code', 0.5, 0.5, 0.05, 0.05)
    truth = {'i1': [a, q], 'i2': [b]}
    preds = {'i1': [(a, 0.9), (Label('survivor', 0.5, 0.9, 0.1, 0.1), 0.8),
                    (q, 0.2)],
             'i2': [(b, 0.5)]}
    m = {x.cls: x for x in evaluate(truth, preds, CLASSES, 0.35)}
    # survivor: TP 0.9, FP 0.8, TP 0.5 -> AP = 0.5 * 1 + 0.5 * 2/3
    assert m['survivor'].ap50 == pytest.approx(0.5 + 1 / 3)
    assert m['survivor'].recall == 1.0
    assert m['survivor'].precision == pytest.approx(2 / 3)
    assert m['qr_code'].ap50 == pytest.approx(1.0)
    assert m['qr_code'].recall == 0.0          # below the threshold
    assert m['stairs'].truths == 0


@pytest.mark.parametrize('geom,ask,expected', [
    ('slots', 'slots', ('slots', False)),
    ('other', 'other', ('uneven_terrain', False)),
    ('other', 'slots', ('slots', True)),
    ('slots', 'other', ('uneven_terrain', True)),
    ('', 'slots', ('slots', True)),
    ('none', 'slots', ('slots', True)),
    ('', 'other', ('uneven_terrain', False)),
    ('', 'unsure', ('uneven_terrain', True)),
    ('', '', ('uneven_terrain', True)),
    ('slots', '', ('slots', True)),
    ('other', '', ('uneven_terrain', True)),
    ('other', 'unsure', ('uneven_terrain', True)),
    ('slots', 'unsure', ('slots', True)),
])
def test_terrain_relabel(geom, ask, expected):
    assert terrain_relabel(geom, ask) == expected


def test_confusion_names_each_truth_box_by_its_best_prediction():
    s1 = Label('slots', 0.3, 0.5, 0.2, 0.2)
    s2 = Label('slots', 0.7, 0.5, 0.2, 0.2)
    s3 = Label('slots', 0.5, 0.2, 0.1, 0.1)
    truth = {'a': [s1, s2, s3, Label('stairs', 0.5, 0.8, 0.2, 0.2)]}
    preds = {'a': [(Label('slots', 0.3, 0.5, 0.2, 0.2), 0.9),
                   (Label('uneven_terrain', 0.31, 0.5, 0.2, 0.2), 0.5),
                   (Label('uneven_terrain', 0.7, 0.5, 0.2, 0.2), 0.6),
                   (Label('slots', 0.5, 0.2, 0.1, 0.1), 0.2)]}  # low score
    assert confusion(truth, preds, 'slots', 0.35) == {
        'slots': 1, 'uneven_terrain': 1, 'missed': 1}
    assert confusion(truth, preds, 'slots', 0.1)['slots'] == 2
