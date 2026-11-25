#!/usr/bin/env python3
r"""
Write the Ultralytics dataset file for detector training (P8, task 4).

From <dataset>/index.csv and the label files: train = labelled 'train'
frames except the last --val-fraction of each bag by time (validation, so
near-identical neighbouring frames do not sit on both sides); test = the
labelled 'eval' frames (walk B, never trained on). Images listed in
<dataset>/dropped.txt are left out. Writes <dataset>/{train,val,test}.txt
and <dataset>/<--yaml> (default p8.yaml). Plain Python (no ROS), runs in any environment.

Usage:
  python3 tools/p8_dataset_yaml.py bags/p8_dataset [--val-fraction 0.15]
"""

import argparse
import collections
import csv
import os
import sys

# P8b adds 'slots' (class 5); P8 labels never use it, so the P8 lists are
# unchanged apart from the YAML's names.
CLASSES = ['survivor', 'qr_code', 'curtain', 'stairs', 'uneven_terrain',
           'slots']


def label_file(dataset: str, file: str) -> str:
    """Label path of an image (labels/ mirrors images/)."""
    rel = file[len('images/'):] if file.startswith('images/') else file
    return os.path.join(dataset, 'labels', os.path.splitext(rel)[0] + '.txt')


def main() -> int:
    """Write the split lists and the YAML; exit 1 if nothing is labelled."""
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    ap.add_argument('dataset')
    ap.add_argument('--val-fraction', type=float, default=0.15)
    ap.add_argument('--yaml', default='p8.yaml')
    args = ap.parse_args()
    ds = os.path.abspath(args.dataset)
    dropped = set()
    path = os.path.join(ds, 'dropped.txt')
    if os.path.isfile(path):
        with open(path) as f:
            dropped = {line.strip() for line in f if line.strip()}
    with open(os.path.join(ds, 'index.csv')) as f:
        rows = [r for r in csv.DictReader(f)
                if r['file'] not in dropped
                and os.path.isfile(label_file(ds, r['file']))]
    if not rows:
        print('no labelled images', file=sys.stderr)
        return 1
    splits = collections.defaultdict(list)
    by_bag = collections.defaultdict(list)
    for r in rows:
        if r['split'] == 'eval':
            splits['test'].append(r)
        else:
            by_bag[r['bag']].append(r)
    for bag, items in by_bag.items():
        items.sort(key=lambda r: float(r['t_s'] or 0))
        n_val = int(round(len(items) * args.val_fraction))
        cut = len(items) - n_val
        splits['train'] += items[:cut]
        splits['val'] += items[cut:]
    counts = {}
    for name in ('train', 'val', 'test'):
        with open(os.path.join(ds, name + '.txt'), 'w') as f:
            for r in splits[name]:
                f.write(os.path.join(ds, r['file']) + '\n')
        boxes = collections.Counter()
        for r in splits[name]:
            with open(label_file(ds, r['file'])) as f:
                for line in f:
                    if line.strip():
                        boxes[CLASSES[int(line.split()[0])]] += 1
        counts[name] = (len(splits[name]), dict(boxes))
    with open(os.path.join(ds, args.yaml), 'w') as f:
        f.write(f'path: {ds}\ntrain: train.txt\nval: val.txt\n'
                f'test: test.txt\nnames:\n')
        for i, c in enumerate(CLASSES):
            f.write(f'  {i}: {c}\n')
    for name, (n, boxes) in counts.items():
        print(f'{name}: {n} images, boxes {boxes}')
    print(f'wrote {os.path.join(ds, args.yaml)}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
