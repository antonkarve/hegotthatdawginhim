#!/usr/bin/env python3
r"""
Contact sheets of labelled frames for checking every label (P8, task 3).

Draws each image's YOLO boxes (class colour and name) on a thumbnail,
numbered, 12 per sheet (4 x 3), and writes <out>/sheet_NNN.jpg plus
<out>/sheets.csv mapping each sheet tile to its image. Corrections go in a
CSV of 'file,action' rows (action: drop = remove the image from training,
empty = no boxes, relabel = query again), applied by --apply.

Usage (workspace sourced):
  python3 tools/label_review.py bags/p8_dataset --out bags/p8_dataset/review \
      [--split train] [--bags <bag> ...] [--only-boxed]
  python3 tools/label_review.py bags/p8_dataset --apply fixes.csv
"""

import argparse
import csv
import os
import sys

import cv2
import numpy as np

from lite3_perception.core.labels import from_yolo_lines

# P8b adds 'slots' as class 5 (labels_p8b/); the P8 labels never use it.
CLASSES = ['survivor', 'qr_code', 'curtain', 'stairs', 'uneven_terrain',
           'slots']
COLOURS = {'survivor': (0, 0, 255), 'qr_code': (255, 0, 255),
           'curtain': (255, 255, 0), 'stairs': (0, 255, 0),
           'uneven_terrain': (0, 165, 255), 'slots': (255, 0, 0)}
TILE_W, TILE_H, COLS, ROWS = 480, 270, 4, 3


LABELS_DIR = ['labels']


def label_path(dataset: str, file: str) -> str:
    """Label file of an image."""
    rel = file[len('images/'):] if file.startswith('images/') else file
    return os.path.join(dataset, LABELS_DIR[0],
                        os.path.splitext(rel)[0] + '.txt')


def tile(dataset: str, file: str, number: int) -> np.ndarray:
    """One numbered thumbnail with its boxes."""
    img = cv2.imread(os.path.join(dataset, file))
    out = cv2.resize(img, (TILE_W, TILE_H)) if img is not None else \
        np.zeros((TILE_H, TILE_W, 3), np.uint8)
    path = label_path(dataset, file)
    labels = []
    if os.path.isfile(path):
        with open(path) as f:
            labels = from_yolo_lines(f.read().splitlines(), CLASSES)
    # Box numbers are line numbers among the file's non-empty lines, as
    # relabel_terrain.py's --overrides CSV (file,box,class) expects.
    for i, lab in enumerate(labels):
        x1, y1, x2, y2 = lab.corners()
        p1 = (int(x1 * TILE_W), int(y1 * TILE_H))
        p2 = (int(x2 * TILE_W), int(y2 * TILE_H))
        cv2.rectangle(out, p1, p2, COLOURS[lab.cls], 2)
        cv2.putText(out, f'{i}:{lab.cls[:6]}', (p1[0] + 2, max(p1[1] + 12, 12)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.4, COLOURS[lab.cls], 1)
    text = f'{number} {os.path.basename(file)}'
    if not os.path.isfile(path):
        text += ' UNLABELLED'
    cv2.putText(out, text, (4, TILE_H - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.45,
                (0, 0, 0), 3)
    cv2.putText(out, text, (4, TILE_H - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.45,
                (255, 255, 255), 1)
    return out


def main() -> int:
    """Write sheets, or apply a fixes file."""
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    ap.add_argument('dataset')
    ap.add_argument('--out', default='')
    ap.add_argument('--split', default='')
    ap.add_argument('--bags', nargs='*', default=[])
    ap.add_argument('--only-boxed', action='store_true',
                    help='only images with at least one box')
    ap.add_argument('--apply', default='', help='fixes CSV to apply')
    ap.add_argument('--labels-dir', default='labels')
    ap.add_argument('--files', default='',
                    help='text file of image paths to show (index order)')
    args = ap.parse_args()
    LABELS_DIR[0] = args.labels_dir

    if args.apply:
        drops = os.path.join(args.dataset, 'dropped.txt')
        n = 0
        with open(args.apply) as f, open(drops, 'a') as d:
            for row in csv.DictReader(f):
                path = label_path(args.dataset, row['file'])
                if row['action'] == 'drop':
                    d.write(row['file'] + '\n')
                elif row['action'] == 'empty':
                    open(path, 'w').close()
                elif row['action'] == 'relabel' and os.path.isfile(path):
                    os.remove(path)
                else:
                    continue
                n += 1
        print(f'applied {n} fixes')
        return 0

    with open(os.path.join(args.dataset, 'index.csv')) as f:
        rows = [r for r in csv.DictReader(f)
                if (not args.split or r['split'] == args.split)
                and (not args.bags or r['bag'] in args.bags)]
    if args.files:
        with open(args.files) as f:
            wanted = {line.strip() for line in f if line.strip()}
        rows = [r for r in rows if r['file'] in wanted]
    if args.only_boxed:
        rows = [r for r in rows if os.path.isfile(label_path(
            args.dataset, r['file'])) and os.path.getsize(label_path(
                args.dataset, r['file'])) > 0]
    os.makedirs(args.out, exist_ok=True)
    per = COLS * ROWS
    with open(os.path.join(args.out, 'sheets.csv'), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['sheet', 'tile', 'file'])
        for s in range(0, len(rows), per):
            chunk = rows[s:s + per]
            tiles = [tile(args.dataset, r['file'], i + 1)
                     for i, r in enumerate(chunk)]
            tiles += [np.zeros((TILE_H, TILE_W, 3), np.uint8)] * \
                (per - len(tiles))
            sheet = cv2.vconcat([cv2.hconcat(tiles[r * COLS:(r + 1) * COLS])
                                 for r in range(ROWS)])
            name = f'sheet_{s // per:03d}.jpg'
            cv2.imwrite(os.path.join(args.out, name), sheet,
                        [cv2.IMWRITE_JPEG_QUALITY, 80])
            for i, r in enumerate(chunk):
                w.writerow([name, i + 1, r['file']])
    print(f'{len(rows)} images on {(len(rows) + per - 1) // per} sheets in '
          f'{args.out}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
