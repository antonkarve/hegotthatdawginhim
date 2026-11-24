#!/usr/bin/env python3
r"""
Label detector training frames with Gemini (P8, task 2).

For every image in <dataset>/index.csv (optionally one split), asks Gemini
for the boxes of our five detector classes (core/labels.py conversions) and
writes a YOLO label file <dataset>/labels/<same path>.txt; an empty file
means "nothing of ours in view". Images that already have a label file are
skipped, so the run can be stopped and resumed. Every reply goes to
<dataset>/<labels dir>_replies.jsonl.

Requests are paced to --rpm and retried after a rate-limit reply (HTTP 429
or 503, honouring Retry-After); each call is priced into the same ledger as
tools/vlm_eval.py and the run stops before the budget would be passed.

Usage (workspace sourced, key loaded):
  python3 tools/gemini_label.py bags/p8_dataset --model gemini-3.1-flash-lite \
      --price-in 0.25 --price-out 1.50 [--split train] [--limit 50] [--rpm 30]
"""

import argparse
import csv
import json
import os
import sys
import time

import cv2

from lite3_perception.core import vlm_backends as vb
from lite3_perception.core.competition import load_competition
from lite3_perception.core.labels import from_box_2d, to_yolo_lines
from vlm_eval import CONFIG, ledger_total

CLASSES = ['survivor', 'qr_code', 'curtain', 'stairs', 'uneven_terrain']

PROMPT = """\
This image is from a camera on a quadruped robot in an indoor robotics
competition arena: a grid of cells about 1 m wide with low grey wall panels
and aluminium frames, inside a large hall. Find every instance of these
classes and return a tight bounding box for each:

- survivor: a printed picture of a person (a photo printed on paper or card,
  usually stuck on a wall panel or prop). NOT a real, living person, and not
  people on large banners, screens or posters outside the arena.
- qr_code: a printed QR code (a square black-and-white pixel pattern), any
  size, including small ones and ones printed on the same sheet as a
  picture. Yellow triangular hazard warning signs are NOT QR codes and NOT
  survivors: never box them.
- curtain: a hanging fabric curtain or sheet that closes an opening of the
  arena, which the robot can push through. NOT the red or dark table skirts
  and drapes around tables in the hall.
- stairs: a staircase or its steps (for example steel checker-plate steps
  with handrails), including a partial view of it.
- uneven_terrain: rough-terrain props covering the floor of an arena cell:
  loose wooden blocks, wooden slats or frames laid on the floor, slanted
  boards, rollers. NOT wall panels, not flat floor, and not stages,
  platforms, pallets or boards outside the arena walls.

Rules: survivor, qr_code and uneven_terrain only count inside the arena
(within or on its walls); box only what is visible in the image; one box per instance (each
QR code and each printed picture separately; a whole staircase, terrain
patch or curtain as one box); include objects that are partly cut off at
the image edge or partly hidden; if none are visible return an empty list.
Coordinates: box_2d = [ymin, xmin, ymax, xmax], each an integer from 0 to
1000, relative to the image height (y) and width (x).
"""

# Re-query one class with a tighter convention (--relabel); other classes'
# boxes are kept.
CLASS_PROMPTS = {
    'stairs': """\
This image is from a camera on a quadruped robot in an indoor robotics
competition arena. Find every staircase: in this arena, steel checker-plate
steps on an aluminium frame (other staircases may appear in the hall).

Return one box per staircase that tightly covers only its steps: the
treads and risers, and the side stringers directly beside them. Do NOT
include the handrails, posts or frame above the top step, the wall or hall
behind, wooden terrain blocks, ramps, slanted boards or people. When the
robot is close and sees only some steps, box those visible steps. If no
step is visible (only rails or frame), return an empty list.
Coordinates: box_2d = [ymin, xmin, ymax, xmax], each an integer from 0 to
1000, relative to the image height (y) and width (x).
""",
}

SCHEMA = {
    'type': 'object',
    'properties': {
        'objects': {
            'type': 'array',
            'items': {
                'type': 'object',
                'properties': {
                    'label': {'type': 'string', 'enum': CLASSES},
                    'box_2d': {'type': 'array', 'items': {'type': 'integer'},
                               'minItems': 4, 'maxItems': 4},
                },
                'required': ['label', 'box_2d'],
            },
        },
    },
    'required': ['objects'],
}


def main() -> int:
    """Label the images; exit 1 without a key or prices."""
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    ap.add_argument('dataset')
    ap.add_argument('--model', required=True)
    ap.add_argument('--thinking-level', default='MINIMAL')
    ap.add_argument('--price-in', type=float, required=True)
    ap.add_argument('--price-out', type=float, required=True)
    ap.add_argument('--split', default='')
    ap.add_argument('--bags', nargs='*', default=[])
    ap.add_argument('--limit', type=int, default=0)
    ap.add_argument('--relabel', default='', choices=[''] + CLASSES,
                    help='re-query only this class in existing label '
                    'files, replacing its boxes (CLASS_PROMPTS)')
    ap.add_argument('--min-area', type=float, default=0.0,
                    help='relabel: drop new boxes smaller than this '
                    'fraction of the image')
    ap.add_argument('--labels-dir', default='labels',
                    help='folder under the dataset for the label files')
    ap.add_argument('--files', default='',
                    help='text file of image paths (as in index.csv) to label')
    ap.add_argument('--rpm', type=float, default=30.0)
    ap.add_argument('--max-side', type=int, default=1280,
                    help='images larger than this are scaled down to send')
    ap.add_argument('--timeout', type=float, default=30.0)
    ap.add_argument('--retries', type=int, default=4)
    ap.add_argument('--budget-usd', type=float, default=5.0)
    ap.add_argument('--ledger', default=os.path.expanduser(
        '~/perception_logs/vlm_spend.jsonl'))
    args = ap.parse_args()

    comp = load_competition(os.path.join(CONFIG, 'competition.yaml'))
    key = os.environ.get(comp.cloud_vlm.api_key_env, '')
    if not key:
        print(f'set ${comp.cloud_vlm.api_key_env}', file=sys.stderr)
        return 1
    backend = vb.GeminiBackend(args.model, key, SCHEMA, args.thinking_level)
    with open(os.path.join(args.dataset, 'index.csv')) as f:
        rows = [r for r in csv.DictReader(f)
                if (not args.split or r['split'] == args.split)
                and (not args.bags or r['bag'] in args.bags)]
    if args.files:
        with open(args.files) as f:
            wanted = {line.strip() for line in f if line.strip()}
        rows = [r for r in rows if r['file'] in wanted]
    prompt = CLASS_PROMPTS[args.relabel] if args.relabel else PROMPT
    done_path = os.path.join(args.dataset, f'{args.labels_dir}_relabel_'
                             f'{args.relabel}.done')
    done = set()
    if args.relabel and os.path.isfile(done_path):
        with open(done_path) as f:
            done = {line.strip() for line in f}
    todo = []
    for r in rows:
        rel = r['file'][len('images/'):] if r['file'].startswith(
            'images/') else r['file']
        lab = os.path.join(args.dataset, args.labels_dir,
                           os.path.splitext(rel)[0] + '.txt')
        if args.relabel:
            if os.path.isfile(lab) and lab not in done:
                todo.append((r, lab))
        elif not os.path.isfile(lab):
            todo.append((r, lab))
    if args.limit:
        todo = todo[:args.limit]
    spent = ledger_total(args.ledger)
    print(f'{len(todo)} images to label of {len(rows)}; ledger '
          f'US${spent:.4f} of US${args.budget_usd:.2f}')
    period = 60.0 / args.rpm
    last_call = 0.0
    last_cost = 0.001
    run_cost, boxes, failures = 0.0, 0, 0
    replies = open(os.path.join(args.dataset, args.labels_dir +
                                '_replies.jsonl'), 'a')
    for n, (row, lab_path) in enumerate(todo, start=1):
        if spent + last_cost > args.budget_usd:
            print(f'budget: US${spent:.4f} spent; stopping')
            break
        img = cv2.imread(os.path.join(args.dataset, row['file']))
        if img is None:
            continue
        scale = min(1.0, args.max_side / max(img.shape[:2]))
        if scale < 1.0:
            img = cv2.resize(img, None, fx=scale, fy=scale,
                             interpolation=cv2.INTER_AREA)
        jpeg = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY,
                                          90])[1].tobytes()
        reply = None
        for attempt in range(args.retries + 1):
            wait = last_call + period - time.monotonic()
            if wait > 0:
                time.sleep(wait)
            last_call = time.monotonic()
            reply = backend.query(jpeg, prompt, args.timeout)
            cost = vb.estimate_cost_usd(reply.usage, args.price_in,
                                        args.price_out)
            if reply.usage:
                last_cost = cost
            spent += cost
            run_cost += cost
            with open(args.ledger, 'a') as led:
                led.write(json.dumps({'t': time.time(), 'model': args.model,
                                      'usage': reply.usage, 'cost_usd': cost,
                                      'run': 'gemini_label'}) + '\n')
            limited = (not reply.ok and reply.error and
                       (reply.error.startswith('HTTP 429')
                        or reply.error.startswith('HTTP 503')))
            if reply.ok or not limited and attempt >= 1:
                break
            backoff = reply.retry_after_s or min(60.0, 5.0 * 2 ** attempt)
            print(f'  {reply.error}; waiting {backoff:.0f} s')
            time.sleep(backoff)
        labels, err = [], reply.error if reply else 'no reply'
        if reply is not None and reply.ok:
            try:
                objs = json.loads(reply.text)['objects']
                labels = [x for x in (from_box_2d(o.get('label', ''),
                                                  o.get('box_2d', []))
                                      for o in objs) if x is not None]
                err = ''
            except (ValueError, KeyError, TypeError) as e:
                err = f'bad reply: {type(e).__name__}'
        replies.write(json.dumps({'file': row['file'], 'ok': not err,
                                  'error': err, 'text': reply.text if reply
                                  else '', 'usage': reply.usage if reply
                                  else {}}) + '\n')
        replies.flush()
        if err:
            failures += 1
            print(f'{row["file"]}: {err}')
            continue
        os.makedirs(os.path.dirname(lab_path), exist_ok=True)
        lines = to_yolo_lines(labels, CLASSES)
        if args.relabel:
            idx = str(CLASSES.index(args.relabel))
            kept_lines = [line for line in open(lab_path).read().splitlines()
                          if line.strip() and line.split()[0] != idx]
            new = [x for x in labels if x.cls == args.relabel
                   and x.w * x.h >= args.min_area]
            labels = new
            lines = kept_lines + to_yolo_lines(new, CLASSES)
            with open(done_path, 'a') as f:
                f.write(lab_path + '\n')
        with open(lab_path, 'w') as f:
            f.write('\n'.join(lines) + ('\n' if lines else ''))
        boxes += len(labels)
        if n % 25 == 0:
            print(f'{n}/{len(todo)}: {boxes} boxes, {failures} failures, '
                  f'US${run_cost:.4f} this run')
    replies.close()
    print(f'done: {boxes} boxes, {failures} failures; US${run_cost:.4f} '
          f'this run, ledger US${spent:.4f}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
