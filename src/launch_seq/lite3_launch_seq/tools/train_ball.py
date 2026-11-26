#!/usr/bin/env python3
"""
Train the one-class ball YOLO11n and export it to OpenVINO (plan P1-Y, Y4-Y5).

Run with the training venv, not the system Python:

  ~/venvs/launch_seq-train/bin/python tools/train_ball.py DATASET
      [--val-clips A,B] [--epochs 50] [--imgsz 416] [--name ball_y11n_416]
      [--init WEIGHTS]

DATASET is what tools/autolabel.py wrote. Training and validation are split
by clip, never by frame, so validation frames come from clips the model
never saw. Frames listed in DATASET/reject.txt are skipped. The OpenVINO
model goes to models/<name>_openvino/; the checksums to paste into
tools/models.yaml are printed. Weights (.pt), runs and the dataset are not
committed (AGENTS.md 8.1).
"""

import argparse
import glob
import hashlib
import json
import os
import shutil
from typing import Dict, List, Sequence, Tuple

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)


def read_clips(dataset: str) -> Dict[str, bool]:
    """Clip name -> whether it shows the ball, from clips.jsonl."""
    clips: Dict[str, bool] = {}
    with open(os.path.join(dataset, 'clips.jsonl'), encoding='utf-8') as f:
        for line in f:
            if line.strip():
                s = json.loads(line)
                clips[s['clip']] = bool(s['ball'])
    return clips


def read_rejects(dataset: str) -> set:
    """Frame names the owner rejected in review."""
    path = os.path.join(dataset, 'reject.txt')
    if not os.path.exists(path):
        return set()
    with open(path, encoding='utf-8') as f:
        return {os.path.splitext(line.strip())[0] for line in f
                if line.strip() and not line.startswith('#')}


def split_clips(clips: Dict[str, bool], val: Sequence[str] = ()
                ) -> Tuple[List[str], List[str]]:
    """
    Split clip names into train and validation.

    Without val given: about one clip in five, by name order, with at least
    one ball clip and, if there is one, one ball-free clip in validation.
    """
    names = sorted(clips)
    if val:
        unknown = set(val) - set(names)
        if unknown:
            raise SystemExit(f'unknown clips {sorted(unknown)}')
        chosen = set(val)
    else:
        ball = [n for n in names if clips[n]]
        empty = [n for n in names if not clips[n]]
        chosen = set(ball[-max(1, len(ball) // 5):] if ball else [])
        if empty:
            chosen.update(empty[-max(1, len(empty) // 5):])
    train = [n for n in names if n not in chosen]
    if not train or not chosen:
        raise SystemExit('need at least two clips: one to train, one to '
                         'validate')
    return train, sorted(chosen)


def image_list(dataset: str, clips: Sequence[str], rejects: set
               ) -> List[str]:
    """Absolute image paths of the clips, rejected frames left out."""
    out = []
    for c in clips:
        for p in sorted(glob.glob(os.path.join(dataset, 'images', c,
                                               '*.jpg'))):
            if os.path.splitext(os.path.basename(p))[0] not in rejects:
                out.append(os.path.abspath(p))
    return out


def sha256(path: str) -> str:
    """Hex SHA-256 of a file."""
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for block in iter(lambda: f.read(1 << 20), b''):
            h.update(block)
    return h.hexdigest()


def main() -> int:
    """Train, export and print the models.yaml entry."""
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[1])
    ap.add_argument('dataset')
    ap.add_argument('--val-clips', default='')
    ap.add_argument('--epochs', type=int, default=50)
    ap.add_argument('--imgsz', type=int, default=416)
    ap.add_argument('--batch', type=int, default=16)
    ap.add_argument('--name', default='ball_y11n_416')
    ap.add_argument('--init', default='yolo11n.pt',
                    help='starting weights, e.g. an earlier best.pt')
    ap.add_argument('--runs', default=os.path.expanduser(
        '~/sphere_data/runs'))
    args = ap.parse_args()
    ds = os.path.abspath(args.dataset)

    clips = read_clips(ds)
    rejects = read_rejects(ds)
    val_given = [v for v in args.val_clips.split(',') if v]
    train, val = split_clips(clips, val_given)
    lists = {}
    for part, names in (('train', train), ('val', val)):
        imgs = image_list(ds, names, rejects)
        if not imgs:
            raise SystemExit(f'no {part} images')
        lists[part] = os.path.join(ds, f'{part}.txt')
        with open(lists[part], 'w', encoding='utf-8') as f:
            f.write('\n'.join(imgs) + '\n')
        print(f'{part}: {len(imgs)} images from clips {names}')
    data = os.path.join(ds, 'data.yaml')
    with open(data, 'w', encoding='utf-8') as f:
        f.write(f'train: {lists["train"]}\nval: {lists["val"]}\n'
                'nc: 1\nnames:\n  0: ball\n')

    from ultralytics import YOLO
    model = YOLO(args.init)
    model.train(data=data, epochs=args.epochs, imgsz=args.imgsz,
                batch=args.batch, device='cpu', workers=2,
                project=args.runs, name=args.name, exist_ok=True,
                seed=0, deterministic=True)
    best = os.path.join(args.runs, args.name, 'weights', 'best.pt')
    metrics = YOLO(best).val(data=data, imgsz=args.imgsz, device='cpu',
                             split='val')
    print('val mAP50 %.3f mAP50-95 %.3f' % (metrics.box.map50,
                                            metrics.box.map))

    exported = YOLO(best).export(format='openvino', imgsz=args.imgsz,
                                 half=False, int8=False)
    dest = os.path.join(PKG, 'models', args.name + '_openvino')
    if os.path.isdir(dest):
        shutil.rmtree(dest)
    os.makedirs(dest)
    for src in glob.glob(os.path.join(exported, '*')):
        stem, ext = os.path.splitext(os.path.basename(src))
        name = 'ball' + ext if stem == 'best' else os.path.basename(src)
        shutil.copy2(src, os.path.join(dest, name))
    print(f'\nexported to {dest}; add to tools/models.yaml:\n')
    print(f'{args.name}_openvino:')
    print(f'  source_weights: {best}')
    print(f'  source_sha256: {sha256(best)}')
    print(f'  imgsz: {args.imgsz}\n  int8: false\n  classes: 1')
    print(f'  train_clips: {train}\n  val_clips: {val}')
    print(f'  epochs: {args.epochs}')
    print(f'  init: {args.init}')
    print('  val_map50: %.3f' % metrics.box.map50)
    print('  files:')
    for fn in sorted(os.listdir(dest)):
        if fn != 'metadata.yaml':
            print(f'    {fn}: {sha256(os.path.join(dest, fn))}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
