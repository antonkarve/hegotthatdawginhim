#!/usr/bin/env python3
"""
P1 G7: compare our pipeline with Ultralytics predict on the same model.

Runs in the export venv (needs ultralytics), without the ROS environment:

  env -u PYTHONPATH ~/venvs/lite3-export/bin/python tools/check_parity.py \
      --model models/yolo11n_coco_416_openvino test/fixtures/*.jpg

Both sides use the same .xml, threshold and IoU. Ultralytics detections
are filtered to the classes our map keeps. Pass: same number of detections
per image and per class, each matched box IoU >= 0.9, score within 0.02.
Exit code 0 on pass.
"""

import argparse
import os
import sys
import tempfile

import cv2
import numpy as np

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, PKG)

from lite3_perception.core.detection import (  # noqa: E402
    ClassMap, load_yaml, postprocess, preprocess)
from lite3_perception.core.openvino_model import (  # noqa: E402
    load_model_info, OpenVinoDetector)

IOU_MIN = 0.9
SCORE_TOL = 0.02


def iou(a, b) -> float:
    """Return the IoU of two x1 y1 x2 y2 boxes."""
    ix = max(0.0, min(a[2], b[2]) - max(a[0], b[0]))
    iy = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    inter = ix * iy
    union = ((a[2] - a[0]) * (a[3] - a[1])
             + (b[2] - b[0]) * (b[3] - b[1]) - inter)
    return inter / union if union > 0 else 0.0


def main() -> int:
    """Compare on every image; print a line per detection."""
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    parser.add_argument('images', nargs='+')
    parser.add_argument('--model', required=True)
    parser.add_argument('--class-map', default='yolo11n_coco')
    parser.add_argument('--conf', type=float, default=0.35)
    parser.add_argument('--iou', type=float, default=0.5)
    args = parser.parse_args()

    from ultralytics import YOLO

    info = load_model_info(args.model)
    ours_model = OpenVinoDetector(info, 'CPU', 0)
    cmap = ClassMap.build(load_yaml(os.path.join(PKG, 'config',
                                                 'classes.yaml')),
                          args.class_map, info.names)
    # Ultralytics recognises OpenVINO only by a '*_openvino_model' directory
    # name, so point it at a symlink to the same directory.
    link_dir = tempfile.mkdtemp(prefix='parity_')
    link = os.path.join(link_dir, 'model_openvino_model')
    os.symlink(os.path.abspath(args.model), link)
    theirs_model = YOLO(link, task='detect')

    failures = 0
    for path in args.images:
        img = cv2.imread(path)
        tensor, lb = preprocess(img, info.imgsz)
        ours = postprocess(ours_model.infer(tensor), lb, cmap, args.conf,
                           args.iou, 300)
        res = theirs_model.predict(img, imgsz=info.imgsz, conf=args.conf,
                                   iou=args.iou, verbose=False)[0]
        theirs = []
        for xyxy, conf, cls in zip(res.boxes.xyxy.cpu().numpy(),
                                   res.boxes.conf.cpu().numpy(),
                                   res.boxes.cls.cpu().numpy()):
            name = cmap.lookup(int(cls))
            if name is not None:
                theirs.append((name, float(conf), [float(v) for v in xyxy]))
        print(f'{os.path.basename(path)}: ours {len(ours)}, '
              f'ultralytics {len(theirs)}')
        if len(ours) != len(theirs):
            failures += 1
        unmatched = list(theirs)
        for d in ours:
            box = [d.x1, d.y1, d.x2, d.y2]
            cands = [t for t in unmatched if t[0] == d.class_name]
            best = max(cands, key=lambda t: iou(box, t[2]), default=None)
            if best is None:
                print(f'  FAIL {d.class_name} {d.score:.3f} unmatched')
                failures += 1
                continue
            unmatched.remove(best)
            o = iou(box, best[2])
            ds = abs(d.score - best[1])
            ok = o >= IOU_MIN and ds <= SCORE_TOL
            failures += 0 if ok else 1
            print(f'  {"ok  " if ok else "FAIL"} {d.class_name} '
                  f'score {d.score:.3f}/{best[1]:.3f} iou {o:.3f} '
                  f'box {np.round(box).astype(int).tolist()}')
        for t in unmatched:
            print(f'  FAIL ultralytics-only {t[0]} {t[1]:.3f}')
            failures += 1
    print('PASS' if failures == 0 else f'FAIL ({failures})')
    return 0 if failures == 0 else 1


if __name__ == '__main__':
    sys.exit(main())
