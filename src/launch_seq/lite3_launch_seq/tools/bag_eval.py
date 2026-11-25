#!/usr/bin/env python3
"""
Run the balloon detector over a bag and score it against hand labels (P1-A1).

  python3 tools/bag_eval.py <bag> [--labels L.csv] [--out DIR] [--topic T]

Without --labels it writes DIR/detections.csv (t, cx, cy, conf; empty cx
when nothing was found) and DIR/overlay.mp4 for review. Copy the CSV,
correct cx/cy by hand (empty cx: no balloon in view) and pass it back as
--labels to get the gate numbers. Exit code 1 if a target is missed.
"""

import argparse
import csv
import math
import os
import time

import cv2
import numpy as np

from _common import balloon_params, DEFAULT_TOPIC, frames, load_params
from lite3_launch_seq.core import balloon

TARGETS = {'detect_rate': 0.90, 'false_rate': 0.01, 'median_err_px': 10.0}


def read_labels(path: str) -> dict:
    """Read t -> (cx, cy) or None from a labels CSV."""
    out = {}
    with open(path, newline='', encoding='utf-8') as f:
        for row in csv.DictReader(f):
            t = round(float(row['t']), 3)
            out[t] = None if not row['cx'] else (float(row['cx']),
                                                 float(row['cy']))
    return out


def score(rows, labels) -> dict:
    """Compute the P1-A1 metrics from detections and labels."""
    pos = hit = neg = false = 0
    errs = []
    for t, det in rows:
        key = round(t, 3)
        if key not in labels:
            continue
        lab = labels[key]
        if lab is None:
            neg += 1
            false += det is not None
        else:
            pos += 1
            if det is not None:
                hit += 1
                errs.append(math.hypot(det.cx - lab[0], det.cy - lab[1]))
    return {
        'labelled_with_balloon': pos, 'labelled_without': neg,
        'detect_rate': hit / pos if pos else float('nan'),
        'false_rate': false / neg if neg else float('nan'),
        'median_err_px': float(np.median(errs)) if errs else float('nan'),
    }


def main() -> int:
    """Run the evaluation; return the process exit code."""
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[1])
    ap.add_argument('bag')
    ap.add_argument('--labels')
    ap.add_argument('--out', default='bag_eval_out')
    ap.add_argument('--topic', default=DEFAULT_TOPIC)
    ap.add_argument('--config', default=None)
    args = ap.parse_args()
    cfg = load_params(args.config) if args.config else load_params()
    p = balloon_params(cfg)
    os.makedirs(args.out, exist_ok=True)

    rows, times, writer = [], [], None
    prev = None
    for t, bgr in frames(args.bag, args.topic):
        t0 = time.perf_counter()
        det = balloon.detect(bgr, p, prev)
        times.append(time.perf_counter() - t0)
        prev = None if det is None else (det.cx, det.cy)
        rows.append((t, det))
        if writer is None:
            h, w = bgr.shape[:2]
            writer = cv2.VideoWriter(os.path.join(args.out, 'overlay.mp4'),
                                     cv2.VideoWriter_fourcc(*'mp4v'), 15,
                                     (w, h))
        text = 't=%.2f %s' % (t, 'none' if det is None else 'err=%+.0f' %
                              (det.cx - bgr.shape[1] / 2))
        writer.write(balloon.draw_overlay(bgr, det, text))
    if writer is not None:
        writer.release()

    with open(os.path.join(args.out, 'detections.csv'), 'w', newline='',
              encoding='utf-8') as f:
        w = csv.writer(f)
        w.writerow(['t', 'cx', 'cy', 'conf'])
        for t, d in rows:
            w.writerow(['%.3f' % t] + (['', '', ''] if d is None else
                       ['%.1f' % d.cx, '%.1f' % d.cy, '%.2f' % d.confidence]))
    print(f'{len(rows)} frames, detected in '
          f'{sum(d is not None for _, d in rows)}; median detector time '
          f'{1000 * float(np.median(times)) if times else float("nan"):.2f}'
          f' ms; wrote {args.out}/')
    if not args.labels:
        return 0
    m = score(rows, read_labels(args.labels))
    ok = (m['detect_rate'] >= TARGETS['detect_rate']
          and m['false_rate'] <= TARGETS['false_rate']
          and m['median_err_px'] <= TARGETS['median_err_px'])
    for k, v in m.items():
        print(f'  {k}: {v:.3f}' if isinstance(v, float) else f'  {k}: {v}')
    print('PASS' if ok else 'FAIL', TARGETS)
    return 0 if ok else 1


if __name__ == '__main__':
    raise SystemExit(main())
