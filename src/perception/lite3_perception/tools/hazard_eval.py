#!/usr/bin/env python3
r"""
Evaluate a VLM's hazard-sign answers on annotated frames (P4, hazards).

Reads a samples file (core/hazard_score.py; one camera view per sample with
the signs that must and may be named, and a condition tag), builds each
request with the production prompt and core/frames.mosaic, queries the
backend and scores the hazard labels per condition.

Variants: 'single' sends the view alone (the largest it can be); 'grid'
tiles it with the samples file's sign-free filler views, so it gets the
tile size of a production three-view request without changing the answer.

Output folder: requests/*.jpg, replies.jsonl, summary.txt. Cloud calls are
priced and added to the same ledger as tools/vlm_eval.py, with the same
budget stop.

Usage (workspace sourced, key loaded):
  python3 tools/hazard_eval.py bags/walk_cells_HAZARDS_<date> \
      --samples docs/perception/truth/walk_cells_HAZARDS_<date>/hazard_samples.yaml \
      --backend cloud --model gemini-3.1-flash-lite --price-in 0.25 \
      --price-out 1.50 --variants single grid --out ~/perception_logs/<run>
"""

import argparse
import json
import os
import sys
import time

import cv2
import yaml

from lite3_perception.core import vlm_backends as vb
from lite3_perception.core.competition import load_competition
from lite3_perception.core.frames import mosaic
from lite3_perception.core.hazard_score import parse_samples, score, totals
from lite3_perception.core.validation import validate_reply
from vlm_eval import CONFIG, frames_at, GUESS_COST_TOKENS, ledger_total


def main() -> int:
    """Run the samples; exit 1 on a missing key or bad samples."""
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    ap.add_argument('bag')
    ap.add_argument('--samples', required=True)
    ap.add_argument('--backend', choices=('course', 'cloud'), required=True)
    ap.add_argument('--model', default='')
    ap.add_argument('--thinking-level', default='MINIMAL')
    ap.add_argument('--variants', nargs='+', default=['single', 'grid'],
                    choices=('single', 'grid'))
    ap.add_argument('--repeat', type=int, default=1)
    ap.add_argument('--only', nargs='*', default=[],
                    help='sample ids to run (default all)')
    ap.add_argument('--out', required=True)
    ap.add_argument('--timeout', type=float, default=20.0)
    ap.add_argument('--price-in', type=float, default=0.0)
    ap.add_argument('--price-out', type=float, default=0.0)
    ap.add_argument('--budget-usd', type=float, default=3.0)
    ap.add_argument('--ledger', default=os.path.expanduser(
        '~/perception_logs/vlm_ledger.jsonl'))
    ap.add_argument('--prompts', default=os.path.join(CONFIG, 'prompts.yaml'))
    ap.add_argument('--dry', action='store_true',
                    help='write the request images only')
    args = ap.parse_args()

    comp = load_competition(os.path.join(CONFIG, 'competition.yaml'))
    with open(args.samples) as f:
        data = yaml.safe_load(f)
    samples = parse_samples(data['samples'], comp.vocab.hazard_labels)
    if args.only:
        samples = [s for s in samples if s.sample_id in args.only]
    fillers = [(f['camera'], float(f['t'])) for f in data.get('fillers', [])]
    with open(args.prompts) as f:
        prompt = vb.build_prompt(yaml.safe_load(f)['cell_prompt'], comp.vocab)
    backend = None
    if not args.dry:
        if args.backend == 'cloud':
            key = os.environ.get(comp.cloud_vlm.api_key_env, '')
            if not key or not args.model or args.price_in <= 0 \
                    or args.price_out <= 0:
                print(f'cloud needs ${comp.cloud_vlm.api_key_env}, --model, '
                      '--price-in and --price-out', file=sys.stderr)
                return 1
            backend = vb.GeminiBackend(args.model, key,
                                       vb.response_schema(comp.vocab),
                                       args.thinking_level)
        else:
            backend = vb.CourseBackend(comp.course_vlm_url, comp.group_id)

    times = sorted({s.t for s in samples} | {t for _, t in fillers})
    frames = frames_at(args.bag, times)
    filler_views = [(c, frames[t][c]) for c, t in fillers
                    if c in frames.get(t, {})]
    os.makedirs(os.path.join(args.out, 'requests'), exist_ok=True)
    spent = ledger_total(args.ledger)
    last_cost = (GUESS_COST_TOKENS[0] * args.price_in
                 + GUESS_COST_TOKENS[1] * args.price_out) / 1e6
    results = {v: [] for v in args.variants}
    run_cost, stopped = 0.0, False
    with open(os.path.join(args.out, 'replies.jsonl'), 'a',
              encoding='utf-8') as out:
        for sample in samples:
            view = frames.get(sample.t, {}).get(sample.camera)
            if view is None:
                print(f'{sample.sample_id}: no {sample.camera} frame near '
                      f'{sample.t} s', file=sys.stderr)
                continue
            for variant in args.variants:
                views = [(sample.camera, view)]
                if variant == 'grid':
                    views += filler_views
                (_, img), = mosaic(views, 'grid')
                name = f'{sample.sample_id}_{variant}.jpg'
                jpeg = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY,
                                                  85])[1].tobytes()
                with open(os.path.join(args.out, 'requests', name), 'wb') as f:
                    f.write(jpeg)
                if args.dry:
                    continue
                for _ in range(args.repeat):
                    if args.backend == 'cloud' and \
                            spent + last_cost > args.budget_usd:
                        print(f'budget: US${spent:.4f} spent; stopping')
                        stopped = True
                        break
                    reply = backend.query(jpeg, prompt, args.timeout)
                    cost = 0.0
                    if args.backend == 'cloud':
                        cost = vb.estimate_cost_usd(reply.usage, args.price_in,
                                                    args.price_out)
                        if reply.usage:
                            last_cost = cost
                        spent += cost
                        run_cost += cost
                        with open(args.ledger, 'a') as led:
                            led.write(json.dumps({
                                't': time.time(), 'model': args.model,
                                'usage': reply.usage, 'cost_usd': cost,
                                'run': args.out}) + '\n')
                    parsed, err, _ = (validate_reply(reply.text, comp.vocab)
                                      if reply.ok else
                                      (None, reply.error, False))
                    labels = list(parsed.hazard_labels) if parsed else []
                    s = score(sample, labels)
                    if parsed is not None:
                        results[variant].append((sample, s))
                    out.write(json.dumps({
                        'sample': sample.sample_id, 'variant': variant,
                        'condition': sample.condition, 'ok': parsed is not None,
                        'error': err, 'hazards': labels,
                        'required': list(sample.required),
                        'optional': list(sample.optional),
                        'missed': list(s.missed), 'false': list(s.false),
                        'text': reply.text, 'latency_s': reply.latency_s,
                        'usage': reply.usage, 'cost_usd': cost,
                        'image': name}) + '\n')
                    out.flush()
                    mark = 'ok' if s.exact else (
                        f'missed {list(s.missed)} false {list(s.false)}')
                    print(f'{sample.sample_id:11s} {variant:6s} '
                          f'{sample.condition:7s} -> {labels} {mark}'
                          if parsed else
                          f'{sample.sample_id:11s} {variant:6s} NO ANSWER: '
                          f'{err}')
                if stopped:
                    break
            if stopped:
                break
    if args.dry:
        print(f'request images in {args.out}/requests')
        return 0
    lines = []
    for variant, res in results.items():
        lines.append(f'== {variant}: {len(res)} valid answers')
        for cond, t in sorted(totals(res).items()):
            lines.append(
                f'  {cond:8s} answers {t.answers:3d}  required found '
                f'{t.found}/{t.required}  false alarms {t.false} '
                f'{t.false_labels or ""}  exact {t.exact}/{t.answers}')
    lines.append(f'cost this run US${run_cost:.4f}; ledger US${spent:.4f}')
    text = '\n'.join(lines)
    print(text)
    with open(os.path.join(args.out, 'summary.txt'), 'a') as f:
        f.write(text + '\n')
    return 0


if __name__ == '__main__':
    sys.exit(main())
