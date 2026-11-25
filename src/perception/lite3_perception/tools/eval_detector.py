#!/usr/bin/env python3
r"""
Evaluate a detector on labelled images with our pipeline (P8, task 6).

Runs an OpenVINO model through the deployed code (core/detection.py
preprocess and postprocess, the class map from config/classes.yaml) on the
images listed in a split file (p8_dataset_yaml.py), and scores it against
the YOLO label files (core/labels.py evaluate): AP50 per class, and recall
and precision at the deployed score threshold. The COCO model is scored on
the same images with person -> survivor (its only mapped class), as the
baseline of the P8 gate ("survivor >= pretrained baseline"). The COCO model
boxes the person in a print, the labels (Gemini) the whole sheet, so the
baseline is compared at --iou 0.25 as well as 0.5.

Usage (workspace sourced):
  python3 tools/eval_detector.py --model models/<name>_openvino \
      --class-map <name> --list bags/p8_dataset/test.txt [--score 0.35] \
      [--out results.yaml]
"""

import argparse
import math
import os
import sys

import cv2
import yaml

from lite3_perception.core.detection import (
    ClassMap, load_yaml, postprocess, preprocess)
from lite3_perception.core.labels import (
    confusion, evaluate, from_yolo_lines, Label)
from lite3_perception.core.openvino_model import (
    load_model_info, OpenVinoDetector)

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CLASSES = ['survivor', 'qr_code', 'curtain', 'stairs', 'uneven_terrain',
           'slots']


def label_for(image: str) -> str:
    """Return the label file of a dataset image (images/ -> labels/)."""
    head, rel = image.split('/images/', 1)
    return os.path.join(head, 'labels', os.path.splitext(rel)[0] + '.txt')


def main() -> int:
    """Score the model; exit 1 if the list is empty."""
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    ap.add_argument('--model', required=True)
    ap.add_argument('--class-map', required=True)
    ap.add_argument('--list', required=True)
    ap.add_argument('--score', type=float, default=0.35)
    ap.add_argument('--iou', type=float, default=0.5,
                    help='overlap for a match; 0.25 also counts a box on '
                    'the person in a print against a box on the sheet')
    ap.add_argument('--threads', type=int, default=4)
    ap.add_argument('--ignore-small', nargs='*', default=[],
                    metavar='CLASS:AREA',
                    help='leave out labels and predictions of CLASS smaller '
                    'than AREA (fraction of the image), e.g. stairs:0.02 '
                    '(the stairs labels drop smaller boxes)')
    ap.add_argument('--merge', nargs='*', default=[], metavar='FROM:INTO',
                    help='score FROM labels and predictions as INTO, e.g. '
                    'slots:uneven_terrain to compare with a model without '
                    'slots')
    ap.add_argument('--confusion', nargs='*', default=[], metavar='CLASS',
                    help='report what each truth box of CLASS was predicted '
                    'as at the score threshold')
    ap.add_argument('--out', default='')
    args = ap.parse_args()

    model_dir = args.model if os.path.isabs(args.model) else \
        os.path.join(PKG, args.model)
    info = load_model_info(model_dir)
    model = OpenVinoDetector(info, 'CPU', args.threads)
    cmap = ClassMap.build(load_yaml(os.path.join(PKG, 'config',
                                                 'classes.yaml')),
                          args.class_map, info.names)
    with open(args.list) as f:
        images = [line.strip() for line in f if line.strip()]
    if not images:
        print('empty list', file=sys.stderr)
        return 1
    truth, preds = {}, {}
    for image in images:
        img = cv2.imread(image)
        if img is None:
            continue
        h, w = img.shape[:2]
        with open(label_for(image)) as f:
            truth[image] = from_yolo_lines(f.read().splitlines(), CLASSES)
        tensor, lb = preprocess(img, info.imgsz)
        dets = postprocess(model.infer(tensor), lb, cmap, 0.01, 0.5, 100)
        preds[image] = [(Label(d.class_name, (d.x1 + d.x2) / 2 / w,
                               (d.y1 + d.y2) / 2 / h, (d.x2 - d.x1) / w,
                               (d.y2 - d.y1) / h), d.score) for d in dets]
    small = {c: float(a) for c, a in (x.split(':') for x in args.ignore_small)}

    def keep(lab: Label) -> bool:
        return lab.w * lab.h >= small.get(lab.cls, 0.0)
    truth = {k: [g for g in v if keep(g)] for k, v in truth.items()}
    preds = {k: [(p, s) for p, s in v if keep(p)] for k, v in preds.items()}
    into = dict(x.split(':') for x in args.merge)

    def merged(lab: Label) -> Label:
        return Label(into.get(lab.cls, lab.cls), lab.cx, lab.cy, lab.w, lab.h)
    truth = {k: [merged(g) for g in v] for k, v in truth.items()}
    preds = {k: [(merged(p), s) for p, s in v] for k, v in preds.items()}
    metrics = evaluate(truth, preds, CLASSES, args.score, args.iou)
    mapped = {into.get(c, c) for c in cmap._mapping.values()}
    print(f'{os.path.basename(model_dir)} on {len(truth)} images '
          f'(score {args.score}, IoU {args.iou}'
          f'{", ignoring " + " ".join(args.ignore_small) if small else ""}):')
    ap_name = f'AP{int(round(args.iou * 100))}'
    print(f'  {"class":15s} {"truths":>6s} {ap_name:>6s} {"recall":>7s} '
          f'{"precision":>9s}')
    rows = {}
    for m in metrics:
        if m.cls not in mapped:
            note = '  (not a class of this model)'
        else:
            note = ''
        print(f'  {m.cls:15s} {m.truths:6d} {m.ap50:6.3f} '
              f'{m.recall:7.3f} {m.precision:9.3f}{note}')
        rows[m.cls] = {'truths': m.truths, 'ap50': round(m.ap50, 4),
                       'recall': None if math.isnan(m.recall)
                       else round(m.recall, 4),
                       'precision': None if math.isnan(m.precision)
                       else round(m.precision, 4)}
    confusions = {}
    for cls in args.confusion:
        confusions[cls] = confusion(truth, preds, cls, args.score, args.iou)
        print(f'  {cls} truth boxes predicted as: {confusions[cls]}')
    if args.out:
        with open(args.out, 'w') as f:
            yaml.safe_dump({'model': os.path.basename(model_dir),
                            'images': len(truth), 'score': args.score,
                            'iou': args.iou, 'merge': args.merge,
                            'classes': rows, 'confusion': confusions}, f,
                           sort_keys=False)
    return 0


if __name__ == '__main__':
    sys.exit(main())
