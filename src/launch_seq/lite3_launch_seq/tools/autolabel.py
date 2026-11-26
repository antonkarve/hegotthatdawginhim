#!/usr/bin/env python3
"""
Label ball clips with a classical detector, as a YOLO dataset (plan P1-Y, Y2).

  python3 tools/autolabel.py CLIP [CLIP ...] --out DATASET [--no-ball]
                             [--every N] [--backend colour|sphere]
                             [--config FILE]

CLIP is a video, an image, a folder of images or a bag; each is cropped to
640 x 480 like the robot camera. Every Nth frame is kept. The labeller is
config's detector_backend unless --backend is given. For each clip:

  DATASET/images/<clip>/<clip>_<frame>.jpg
  DATASET/labels/<clip>/<clip>_<frame>.txt   "0 cx cy w h" (normalised)
  DATASET/review/<clip>_<page>.jpg           numbered thumbnails with boxes

Clips with the ball: frames where the detector finds nothing are left out
(they cannot be labelled automatically) and listed in the summary. Clips
marked --no-ball: every frame is kept with an empty label (a negative), and
any detection is reported, since it is a false alarm.

Review the sheets, then write the names of wrong frames (as printed on the
thumbnails), one per line, into DATASET/reject.txt; training skips them.
"""

import argparse
import json
import os
import re

import cv2
import numpy as np

from _common import detector, frames, load_params

THUMB_W, THUMB_H = 256, 192
SHEET_COLS, SHEET_ROWS = 6, 5


def clip_name(path: str) -> str:
    """File or folder name, made safe for file names."""
    base = os.path.splitext(os.path.basename(os.path.normpath(path)))[0]
    return re.sub(r'[^A-Za-z0-9_-]+', '_', base) or 'clip'


def yolo_line(cx: float, cy: float, r: float, w: int, h: int) -> str:
    """One YOLO label line for a circle, box clipped to the image."""
    x0, x1 = max(0.0, cx - r), min(float(w), cx + r)
    y0, y1 = max(0.0, cy - r), min(float(h), cy + r)
    return '0 %.6f %.6f %.6f %.6f' % ((x0 + x1) / 2 / w, (y0 + y1) / 2 / h,
                                      (x1 - x0) / w, (y1 - y0) / h)


def thumb(bgr: np.ndarray, det, name: str) -> np.ndarray:
    """Small image with the box and the frame name, for review sheets."""
    img = bgr.copy()
    if det is not None:
        c = (int(round(det.cx)), int(round(det.cy)))
        cv2.circle(img, c, int(round(det.radius)), (0, 255, 0), 3)
        cv2.drawMarker(img, c, (0, 0, 255), cv2.MARKER_CROSS, 20, 2)
    img = cv2.resize(img, (THUMB_W, THUMB_H), interpolation=cv2.INTER_AREA)
    cv2.rectangle(img, (0, 0), (THUMB_W, 18), (0, 0, 0), -1)
    cv2.putText(img, name, (3, 13), cv2.FONT_HERSHEY_SIMPLEX, 0.4,
                (255, 255, 255), 1, cv2.LINE_AA)
    return img


def write_sheets(thumbs, out_dir: str, clip: str) -> int:
    """Write numbered contact sheets; return how many were written."""
    per = SHEET_COLS * SHEET_ROWS
    pages = 0
    for start in range(0, len(thumbs), per):
        page = thumbs[start:start + per]
        page += [np.zeros_like(thumbs[0])] * (per - len(page))
        rows = [np.hstack(page[r * SHEET_COLS:(r + 1) * SHEET_COLS])
                for r in range(SHEET_ROWS)]
        cv2.imwrite(os.path.join(out_dir, f'{clip}_{pages:02d}.jpg'),
                    np.vstack(rows), [cv2.IMWRITE_JPEG_QUALITY, 85])
        pages += 1
    return pages


def label_clip(source: str, out: str, no_ball: bool, every: int,
               detect, params) -> dict:
    """Label one clip; return its summary."""
    clip = clip_name(source)
    img_dir = os.path.join(out, 'images', clip)
    lab_dir = os.path.join(out, 'labels', clip)
    for d in (img_dir, lab_dir, os.path.join(out, 'review')):
        os.makedirs(d, exist_ok=True)
    kept = missed = false_alarms = 0
    thumbs = []
    prev = None
    for i, (_, bgr) in enumerate(frames(source)):
        det = detect(bgr, params, prev)
        prev = None if det is None else (det.cx, det.cy)
        if i % every:
            continue
        name = f'{clip}_{i:05d}'
        if no_ball:
            false_alarms += det is not None
            line = ''
        elif det is None:
            missed += 1
            continue
        else:
            line = yolo_line(det.cx, det.cy, det.radius,
                             bgr.shape[1], bgr.shape[0]) + '\n'
        cv2.imwrite(os.path.join(img_dir, name + '.jpg'), bgr,
                    [cv2.IMWRITE_JPEG_QUALITY, 95])
        with open(os.path.join(lab_dir, name + '.txt'), 'w',
                  encoding='utf-8') as f:
            f.write(line)
        thumbs.append(thumb(bgr, det, name))
        kept += 1
    pages = write_sheets(thumbs, os.path.join(out, 'review'), clip) \
        if thumbs else 0
    return {'clip': clip, 'source': os.path.abspath(source),
            'ball': not no_ball, 'kept': kept,
            'missed_no_detection': missed,
            'false_alarms_in_ball_free_clip': false_alarms,
            'review_sheets': pages}


def main() -> int:
    """Label every clip given; return the process exit code."""
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[1])
    ap.add_argument('clips', nargs='+')
    ap.add_argument('--out', required=True)
    ap.add_argument('--no-ball', action='store_true',
                    help='the clips never show the ball (negatives)')
    ap.add_argument('--every', type=int, default=3,
                    help='keep every Nth frame (default 3)')
    ap.add_argument('--backend', choices=('colour', 'sphere'), default=None,
                    help="labeller; default: config's detector_backend")
    ap.add_argument('--config', default=None)
    args = ap.parse_args()
    if args.every < 1:
        ap.error('--every must be at least 1')
    cfg = load_params(args.config) if args.config else load_params()
    if args.backend:
        cfg = dict(cfg, detector_backend=args.backend)
    detect, params = detector(cfg)
    summaries = []
    for clip in args.clips:
        s = label_clip(clip, args.out, args.no_ball, args.every, detect,
                       params)
        summaries.append(s)
        print(json.dumps(s))
    path = os.path.join(args.out, 'clips.jsonl')
    with open(path, 'a', encoding='utf-8') as f:
        for s in summaries:
            f.write(json.dumps(s) + '\n')
    print(f'review the sheets in {args.out}/review/, list wrong frames in '
          f'{args.out}/reject.txt')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
