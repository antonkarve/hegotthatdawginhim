#!/usr/bin/env python3
"""
Recolour the labelled ball into other colours (plan P1-Y, Y9).

  python3 tools/recolour.py DATASET OUT
      [--colours red,green,pink,yellow,white] [--copies 2]
      [--all-colours-clips Arena_B_ball_2] [--sheet N]

DATASET is what tools/autolabel.py wrote (owner-reviewed). OUT is a new
dataset in the same layout, for tools/train_ball.py and
tools/compare_heldout.py:

- every original clip, linked unchanged;
- for each ball clip, a clip <clip>__mix: each frame recoloured `copies`
  times, the colours taken in turn (copy k of frame i uses colour i + k);
- for each clip in --all-colours-clips, one clip <clip>__<colour> per
  colour, so each colour can be scored on its own.

Only the ball changes: inside an ellipse a little larger than its label box,
feathered at the edge. The hue is replaced and the saturation scaled from
the original, so the glowing core stays pale; white drops the saturation and
lifts the value. The background stays as filmed, so false alarms are still
learned from real footage. Recoloured clips inherit the clip's ball flag.
"""

import argparse
import glob
import json
import os
from typing import Dict, Sequence, Tuple

import numpy as np

# OpenCV hue (0-179) and target saturation (0-255); None: white.
COLOURS: Dict[str, Tuple[int, int]] = {
    'red': (0, 220),
    'green': (60, 200),
    'pink': (165, 120),
    'yellow': (28, 210),
    'white': None,
}
MASK_SCALE = 1.2        # ellipse axes over the label box half sizes
FEATHER = 0.15          # blur sigma as a share of the smaller half axis


def ball_mask(shape: Tuple[int, int], box: Sequence[float]) -> np.ndarray:
    """Feathered 0-1 mask of the ball from a YOLO box (cx, cy, w, h, 0-1)."""
    import cv2
    h, w = shape
    cx, cy, bw, bh = box
    ax = max(1.0, bw * w / 2.0 * MASK_SCALE)
    ay = max(1.0, bh * h / 2.0 * MASK_SCALE)
    m = np.zeros((h, w), np.float32)
    cv2.ellipse(m, (int(round(cx * w)), int(round(cy * h))),
                (int(round(ax)), int(round(ay))), 0, 0, 360, 1.0, -1)
    sigma = max(0.5, FEATHER * min(ax, ay))
    return cv2.GaussianBlur(m, (0, 0), sigma)


def recolour(bgr: np.ndarray, box: Sequence[float], colour: str,
             rng: np.random.Generator) -> np.ndarray:
    """Return a copy of bgr with the ball in box recoloured to colour."""
    import cv2
    if colour not in COLOURS:
        raise ValueError(f'unknown colour {colour}')
    m = ball_mask(bgr.shape[:2], box)
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV).astype(np.float32)
    hh, ss, vv = hsv[..., 0], hsv[..., 1], hsv[..., 2]
    inside = m > 0.5
    s_ref = float(np.percentile(ss[inside], 95)) if inside.any() else 255.0
    s_rel = np.clip(ss / max(s_ref, 1.0), 0.0, 1.0)
    target = COLOURS[colour]
    if target is None:
        h_new = hh
        s_new = ss * rng.uniform(0.05, 0.15)
        v_new = vv + (255.0 - vv) * rng.uniform(0.3, 0.6)
    else:
        hue, sat = target
        h_new = np.full_like(hh, (hue + rng.uniform(-4, 4)) % 180)
        s_new = s_rel * sat * rng.uniform(0.85, 1.1)
        v_new = vv
    out = np.stack([h_new, np.clip(s_new, 0, 255), np.clip(v_new, 0, 255)],
                   axis=-1)
    new = cv2.cvtColor(out.astype(np.uint8), cv2.COLOR_HSV2BGR)
    a = m[..., None]
    return (new.astype(np.float32) * a
            + bgr.astype(np.float32) * (1.0 - a)).round().astype(np.uint8)


def read_box(label_path: str):
    """First box of a YOLO label file, or None for a ball-free frame."""
    if not os.path.exists(label_path):
        return None
    with open(label_path, encoding='utf-8') as f:
        for line in f:
            parts = line.split()
            if len(parts) == 5:
                return [float(v) for v in parts[1:]]
    return None


def _link(src: str, dst: str) -> None:
    os.makedirs(os.path.dirname(dst), exist_ok=True)
    if not os.path.lexists(dst):
        os.symlink(os.path.abspath(src), dst)


def build(dataset: str, out: str, colours: Sequence[str], copies: int,
          all_colour_clips: Sequence[str], seed: int = 0) -> Dict[str, int]:
    """Write OUT; return the number of images per new clip."""
    import cv2
    rng = np.random.default_rng(seed)
    clips = []
    with open(os.path.join(dataset, 'clips.jsonl'), encoding='utf-8') as f:
        clips = [json.loads(line) for line in f if line.strip()]
    os.makedirs(out, exist_ok=True)
    rejects = os.path.join(dataset, 'reject.txt')
    if os.path.exists(rejects):
        _link(rejects, os.path.join(out, 'reject.txt'))
    counts: Dict[str, int] = {}
    new_clips = []
    for c in clips:
        name = c['clip']
        imgs = sorted(glob.glob(os.path.join(dataset, 'images', name,
                                             '*.jpg')))
        for p in imgs:
            stem = os.path.splitext(os.path.basename(p))[0]
            _link(p, os.path.join(out, 'images', name, stem + '.jpg'))
            _link(os.path.join(dataset, 'labels', name, stem + '.txt'),
                  os.path.join(out, 'labels', name, stem + '.txt'))
        new_clips.append(c)
        if not c['ball']:
            continue
        plans = {}
        if name in all_colour_clips:
            for col in colours:
                plans[f'{name}__{col}'] = [[col] for _ in imgs]
        else:
            plans[f'{name}__mix'] = [
                [colours[(i + k) % len(colours)] for k in range(copies)]
                for i in range(len(imgs))]
        for clip_out, per_frame in plans.items():
            n = 0
            for p, cols in zip(imgs, per_frame):
                stem = os.path.splitext(os.path.basename(p))[0]
                box = read_box(os.path.join(dataset, 'labels', name,
                                            stem + '.txt'))
                if box is None:
                    continue
                bgr = cv2.imread(p, cv2.IMREAD_COLOR)
                for col in cols:
                    o_stem = f'{stem}__{col}'
                    o_img = os.path.join(out, 'images', clip_out,
                                         o_stem + '.jpg')
                    o_lab = os.path.join(out, 'labels', clip_out,
                                         o_stem + '.txt')
                    os.makedirs(os.path.dirname(o_img), exist_ok=True)
                    os.makedirs(os.path.dirname(o_lab), exist_ok=True)
                    cv2.imwrite(o_img, recolour(bgr, box, col, rng),
                                [cv2.IMWRITE_JPEG_QUALITY, 92])
                    with open(o_lab, 'w', encoding='utf-8') as f:
                        f.write('0 %.6f %.6f %.6f %.6f\n' % tuple(box))
                    n += 1
            counts[clip_out] = n
            new_clips.append({'clip': clip_out, 'source': c.get('source'),
                              'ball': True, 'recoloured_from': name,
                              'kept': n})
    with open(os.path.join(out, 'clips.jsonl'), 'w', encoding='utf-8') as f:
        for c in new_clips:
            f.write(json.dumps(c) + '\n')
    return counts


def sheet(out: str, clip_glob: str, path: str, n: int = 12) -> None:
    """Contact sheet of recoloured frames, for the owner to look at."""
    import cv2
    files = sorted(glob.glob(os.path.join(out, 'images', clip_glob,
                                          '*.jpg')))
    if not files:
        return
    step = max(1, len(files) // n)
    tiles = []
    for p in files[::step][:n]:
        img = cv2.resize(cv2.imread(p), (320, 240))
        cv2.putText(img, os.path.basename(p)[-18:-4], (5, 230),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
        tiles.append(img)
    while len(tiles) % 4:
        tiles.append(np.zeros_like(tiles[0]))
    rows = [np.hstack(tiles[i:i + 4]) for i in range(0, len(tiles), 4)]
    cv2.imwrite(path, np.vstack(rows))


def main() -> int:
    """Build the recoloured dataset and a review sheet."""
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[1])
    ap.add_argument('dataset')
    ap.add_argument('out')
    ap.add_argument('--colours', default=','.join(COLOURS))
    ap.add_argument('--copies', type=int, default=2)
    ap.add_argument('--all-colours-clips', default='')
    ap.add_argument('--seed', type=int, default=0)
    args = ap.parse_args()
    colours = [c for c in args.colours.split(',') if c]
    for c in colours:
        if c not in COLOURS:
            raise SystemExit(f'unknown colour {c}; known: {list(COLOURS)}')
    counts = build(args.dataset, args.out, colours, args.copies,
                   [c for c in args.all_colours_clips.split(',') if c],
                   args.seed)
    for k, v in counts.items():
        print(f'{k}: {v} images')
    sheet(args.out, '*__mix', os.path.join(args.out, 'review_mix.jpg'))
    sheet(args.out, '*__*', os.path.join(args.out, 'review_all.jpg'), 16)
    print(f'review sheets: {args.out}/review_mix.jpg, review_all.jpg')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
