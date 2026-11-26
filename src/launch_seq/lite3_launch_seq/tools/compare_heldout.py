#!/usr/bin/env python3
"""
Score detectors on held-out clips of a labelled dataset (plan P1-Y, Y8).

  python3 tools/compare_heldout.py DATASET --clips A,B
      [--backends colour,yolo,sphere] [--yolo-model DIR] [--config FILE]

Frames and labels come from DATASET (tools/autolabel.py, owner-reviewed);
rejected frames are skipped. Each detector runs over each clip in frame
order (so tracking works as on the robot) and is scored with the P1-A1
targets of tools/bag_eval.py. Exit code 1 if the yolo backend misses a
target or does worse than colour on any number (P1Y-A3, A4).

Labels made by a detector favour that detector: frames it missed are not in
the dataset, and its centres are the labels. Say which labeller made them
when reporting.
"""

import argparse
import glob
import os
import time

import cv2
import numpy as np

from _common import detector, load_params, PKG_DIR
from bag_eval import score, TARGETS
from lite3_launch_seq.core import ball_yolo, sphere


def clip_frames(dataset: str, clip: str, rejects: set):
    """Yield (name, bgr, label) in frame order; label None for no ball."""
    for img in sorted(glob.glob(os.path.join(dataset, 'images', clip,
                                             '*.jpg'))):
        name = os.path.splitext(os.path.basename(img))[0]
        if name in rejects:
            continue
        lab_path = os.path.join(dataset, 'labels', clip, name + '.txt')
        with open(lab_path, encoding='utf-8') as f:
            parts = f.read().split()
        bgr = cv2.imread(img, cv2.IMREAD_COLOR)
        h, w = bgr.shape[:2]
        lab = None if not parts else (float(parts[1]) * w,
                                      float(parts[2]) * h)
        yield name, bgr, lab


def make(backend: str, cfg: dict, yolo_model: str):
    """Return (detect(bgr, previous), close()) for a backend."""
    if backend == 'yolo':
        sp = sphere.SphereParams(**cfg['sphere'])
        y = dict(cfg['yolo'])
        y.pop('model')
        b = ball_yolo.BallYolo(
            ball_yolo.BallYoloParams(model_dir=yolo_model, **y), sp)
        b.load()
        return b.detect, b.unload
    fn, p = detector(dict(cfg, detector_backend=backend))
    return (lambda bgr, prev: fn(bgr, p, prev)), (lambda: None)


def main() -> int:
    """Score each backend on each clip; return the exit code."""
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[1])
    ap.add_argument('dataset')
    ap.add_argument('--clips', required=True)
    ap.add_argument('--backends', default='colour,yolo')
    ap.add_argument('--yolo-model', default=None)
    ap.add_argument('--config', default=None)
    args = ap.parse_args()
    cfg = load_params(args.config) if args.config else load_params()
    yolo_model = args.yolo_model or os.path.join(
        PKG_DIR, 'models', cfg['yolo']['model'])
    rejects = set()
    rpath = os.path.join(args.dataset, 'reject.txt')
    if os.path.exists(rpath):
        with open(rpath, encoding='utf-8') as f:
            rejects = {ln.strip() for ln in f if ln.strip()}

    results = {}
    for backend in args.backends.split(','):
        detect, close = make(backend, cfg, yolo_model)
        rows, labels, times = [], {}, []
        t = 0.0
        for clip in args.clips.split(','):
            prev = None
            for _, bgr, lab in clip_frames(args.dataset, clip, rejects):
                t0 = time.perf_counter()
                det = detect(bgr, prev)
                times.append(time.perf_counter() - t0)
                prev = None if det is None else (det.cx, det.cy)
                rows.append((t, det))
                labels[round(t, 3)] = lab
                t += 1.0
        close()
        m = score(rows, labels)
        m['median_ms'] = 1000.0 * float(np.median(times))
        results[backend] = m
        print(f'{backend}: ' + ', '.join(
            f'{k} {v:.3f}' if isinstance(v, float) else f'{k} {v}'
            for k, v in m.items()))

    if 'yolo' not in results:
        return 0
    y = results['yolo']
    ok = (y['detect_rate'] >= TARGETS['detect_rate']
          and y['false_rate'] <= TARGETS['false_rate']
          and y['median_err_px'] <= TARGETS['median_err_px'])
    print('P1Y-A3 (targets %s): %s' % (TARGETS, 'PASS' if ok else 'FAIL'))
    if 'colour' in results:
        c = results['colour']
        better = (y['detect_rate'] >= c['detect_rate']
                  and y['false_rate'] <= c['false_rate']
                  and y['median_err_px'] <= c['median_err_px'])
        print('P1Y-A4 (yolo at least as good as colour on all three): %s'
              % ('PASS' if better else 'FAIL'))
        ok = ok and better
    return 0 if ok else 1


if __name__ == '__main__':
    raise SystemExit(main())
