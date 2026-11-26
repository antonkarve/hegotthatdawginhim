#!/usr/bin/env python3
r"""
Benchmark the course VLM server on recorded frames: speed and boxes.

Under the rule update of 2026-11-26 the course server is the only VLM the
robot may use for scene understanding. This measures, on frames from
earlier bags (or a folder of images):

cell  the production cell query: the cameras' frames at one moment as a
      grid mosaic (core/frames.mosaic), the cell prompt (prompts.yaml),
      validated as scene_query does (12.3). Latency, valid replies, and,
      with --truth, the scene against the robot's cell.
box   the scene-box query (10.9): one camera frame, the box prompt, in
      each --box-formats (core/vlm_bench.py). Latency, JSON replies,
      replies with boxes, well-formed and in-range boxes, the coordinate
      range the model used, and an overlay per reply (overlays/) to judge
      by eye whether the boxes sit on the props.

Every image is scaled to fit each --sizes (at most 1024 x 768, the
server's limit). Requests are sent one at a time, as the server takes one
query at a time per group (12.1). --concurrency K (off by default) then
sends K requests at once, to see whether the server queues or refuses
them; use it only when the organisers allow it.

--export DIR writes the sampled moments (each camera's frame as a JPEG,
quality 97, and the truth scene) with a manifest.json to DIR and stops,
so a few MB can be copied to the machine on RI_network instead of the
bags; there, --samples DIR runs the benchmark on them.

Output folder: frames/ (the request images), overlays/, replies.jsonl
(one line per request), summary.txt and summary.json. The course server is
reachable only on RI_network; --dry builds the request images and sends
nothing.

Usage (workspace sourced, on RI_network):
  python3 src/perception/lite3_perception/tools/course_vlm_bench.py \
      --bag bags/walk_cells_B_2026-11-23 \
      --truth docs/perception/truth/walk_cells_B_2026-11-23/truth.yaml \
      --frames 12 --out ~/perception_logs/course_bench/<run>
  [--bag <another bag> ...] [--images <folder of .jpg/.png>]
  [--export <dir> (no server needed)] [--samples <exported dir>]
  [--tests cell box] [--box-formats box2d xyxy_px]
  [--sizes 1024x768 640x480] [--repeat 1] [--concurrency 3]
"""

import argparse
import concurrent.futures as cf
import glob
import json
import os
import sys
import time

import cv2

from lite3_perception.core import scene_boxes as sb
from lite3_perception.core import vlm_backends as vb
from lite3_perception.core import vlm_bench as bench
from lite3_perception.core.competition import load_competition
from lite3_perception.core.frames import fit, mosaic
from lite3_perception.core.validation import validate_reply
import requests
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
CONFIG = os.path.join(HERE, '..', 'config')
ORDER = ('left', 'front', 'right')
MAX_W, MAX_H = 1024, 768          # course server limit (12.1)
COLOURS = [(0, 200, 255), (0, 255, 0), (255, 128, 0), (255, 0, 255),
           (0, 0, 255), (255, 255, 0)]


def parse_size(text: str):
    """Parse 'WxH' to (w, h); sizes above 1024 x 768 are refused."""
    w, h = (int(v) for v in text.lower().split('x'))
    if w <= 0 or h <= 0 or w > MAX_W or h > MAX_H:
        raise argparse.ArgumentTypeError(
            f'{text}: sizes must be within {MAX_W}x{MAX_H}')
    return w, h


def pick_stops(stops, in_scene, n: int):
    """
    Every stop in a scene cell, then others spread evenly, n in all.

    Scene cells are what the scene answers are scored on, so none is left
    out, even beyond n; n 0 takes every stop. Bag order is kept.
    """
    if not n or n >= len(stops):
        return list(stops)
    keep = [i for i, sc in enumerate(in_scene) if sc]
    rest = [i for i, sc in enumerate(in_scene) if not sc]
    k = max(0, n - len(keep))
    if k and rest:
        step = len(rest) / k
        keep += [rest[int(i * step)] for i in range(min(k, len(rest)))]
    return [stops[i] for i in sorted(keep)]


def bag_samples(bag: str, n: int, truth_path: str, cameras):
    """
    Moments from one bag: [(name, {camera: BGR}, truth scene or None)].

    With a truth file, the middles of the stops pick_stops() chooses;
    otherwise n moments spread over the bag.
    """
    import rosbag2_py
    from lite3_perception.core.truth import load_truth
    from vlm_eval import cell_truth, frames_at

    comp = load_competition(os.path.join(CONFIG, 'competition.yaml'))
    if truth_path:
        truth = load_truth(truth_path, comp.vocab)
        stops = pick_stops(truth.stops,
                           [cell_truth(truth, s.cell)[0] != 'none'
                            for s in truth.stops], n)
        times = [(s.t[0] + s.t[1]) / 2.0 for s in stops]
        scenes = [cell_truth(truth, s.cell)[0] for s in stops]
    else:
        info = rosbag2_py.Info().read_metadata(bag, '')
        length = info.duration.nanoseconds / 1e9
        times = [length * (0.05 + 0.9 * (i + 0.5) / n) for i in range(n)]
        scenes = [None] * len(times)
    frames = frames_at(bag, times)
    out = []
    for t, scene in zip(times, scenes):
        views = {c: img for c, img in frames.get(t, {}).items()
                 if c in cameras}
        if views:
            out.append((f'{os.path.basename(bag.rstrip("/"))}_{t:07.1f}s',
                        views, scene))
    return out


def image_samples(folder: str):
    """Every .jpg/.png in a folder as one 'front' view."""
    out = []
    for path in sorted(glob.glob(os.path.join(folder, '*'))):
        if not path.lower().endswith(('.jpg', '.jpeg', '.png')):
            continue
        img = cv2.imread(path)
        if img is not None:
            out.append((os.path.splitext(os.path.basename(path))[0],
                        {'front': img}, None))
    return out


def export_samples(samples, folder: str, quality: int = 97) -> int:
    """Write samples as JPEGs plus manifest.json; return the image count."""
    os.makedirs(folder, exist_ok=True)
    manifest, count = [], 0
    for name, views, truth_scene in samples:
        files = {}
        for cam, img in views.items():
            fname = f'{name}_{cam}.jpg'
            cv2.imwrite(os.path.join(folder, fname), img,
                        [cv2.IMWRITE_JPEG_QUALITY, quality])
            files[cam] = fname
            count += 1
        manifest.append({'name': name, 'truth_scene': truth_scene,
                         'views': files})
    with open(os.path.join(folder, 'manifest.json'), 'w') as f:
        json.dump(manifest, f, indent=1)
    return count


def load_exported(folder: str):
    """Load the samples of a folder written by export_samples()."""
    with open(os.path.join(folder, 'manifest.json')) as f:
        manifest = json.load(f)
    out = []
    for m in manifest:
        views = {}
        for cam, fname in m['views'].items():
            img = cv2.imread(os.path.join(folder, fname))
            if img is None:
                raise FileNotFoundError(os.path.join(folder, fname))
            views[cam] = img
        out.append((m['name'], views, m.get('truth_scene')))
    return out


def encode(img, size, quality: int):
    """Scale to fit size; return (jpeg, sent width, sent height)."""
    small = fit(img, size[0], size[1])
    jpeg = cv2.imencode('.jpg', small, [cv2.IMWRITE_JPEG_QUALITY,
                                        quality])[1].tobytes()
    return jpeg, small.shape[1], small.shape[0]


def draw(img, items, title: str):
    """Overlay of pixel Items on a copy of the frame."""
    out = img.copy()
    for i, it in enumerate(items):
        c = COLOURS[i % len(COLOURS)]
        x1, y1 = int(it.cx - it.w / 2), int(it.cy - it.h / 2)
        x2, y2 = int(it.cx + it.w / 2), int(it.cy + it.h / 2)
        cv2.rectangle(out, (x1, y1), (x2, y2), c, 2)
        cv2.putText(out, f'{it.label}:{it.scene_type}', (x1 + 2, max(14, y1 - 4)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, c, 1, cv2.LINE_AA)
    cv2.putText(out, title, (6, out.shape[0] - 8), cv2.FONT_HERSHEY_SIMPLEX,
                0.5, (255, 255, 255), 1, cv2.LINE_AA)
    return out


def health(url: str, timeout_s: float):
    """GET /health: (ok, body text)."""
    try:
        r = requests.get(url.rstrip('/') + '/health', timeout=timeout_s)
        return r.status_code == 200, r.text.strip()[:300]
    except requests.RequestException as e:
        return False, type(e).__name__


def run_concurrency(url, group_id, jpeg, prompt, k, timeout_s):
    """K requests at once, one session each: [(ok, latency, error)]."""
    def one(_):
        r = vb.CourseBackend(url, group_id).query(jpeg, prompt, timeout_s)
        return r.ok, r.latency_s, r.error
    with cf.ThreadPoolExecutor(k) as pool:
        return list(pool.map(one, range(k)))


def summarise(rows, conc, health_line, args):
    """Return the summary lines and a JSON-able dict."""
    lines = [f'course VLM benchmark {time.strftime("%Y-%m-%d %H:%M")}',
             f'server {args.url}: health {health_line}']
    out = {'health': health_line, 'groups': {}}
    keys = sorted({(r['test'], r['format'], r['size']) for r in rows})
    for test, fmt, size in keys:
        g = [r for r in rows if (r['test'], r['format'], r['size'])
             == (test, fmt, size)]
        name = f'{test}' + (f' {fmt}' if fmt else '') + f' {size}'
        http_ok = [r for r in g if r['http_ok']]
        lat = bench.latency_summary([r['latency_s'] for r in http_ok])
        srv = bench.latency_summary([r['server_s'] for r in http_ok])
        d = {'requests': len(g), 'answered': len(http_ok), 'latency': lat,
             'server': srv,
             'errors': sorted({r['error'][:80] for r in g
                               if not r['http_ok']})}
        lines.append(f'== {name}: {len(g)} requests, answered '
                     f'{len(http_ok)}')
        lines.append(f'  latency (client) {bench.format_latency(lat)}')
        lines.append(f'  processing_time_s (server) '
                     f'{bench.format_latency(srv)}')
        if lat.get('n'):
            lines.append(f'  one at a time: about {60 / lat["median"]:.0f} '
                         'queries a minute')
        if test == 'cell':
            valid = [r for r in http_ok if r['valid']]
            d['valid'] = len(valid)
            lines.append(f'  valid replies {len(valid)}/{len(g)}')
            scored = [r for r in valid if r['truth_scene'] is not None]
            if scored:
                right = sum(r['scene'] == r['truth_scene'] for r in scored)
                d['scene_right'] = [right, len(scored)]
                lines.append(f'  scene right {right}/{len(scored)} '
                             '(robot cell, truth)')
        else:
            j = [r for r in http_ok if r['json_ok']]
            with_boxes = [r for r in j if r['n_in_range'] > 0]
            items = sum(r['n_items'] for r in j)
            wf = sum(r['n_wellformed'] for r in j)
            rng = sum(r['n_in_range'] for r in j)
            lab = sum(r['n_label_ok'] for r in j)
            styles = {}
            for r in j:
                styles[r['style']] = styles.get(r['style'], 0) + 1
            d.update(json_ok=len(j), replies_with_boxes=len(with_boxes),
                     items=items, wellformed=wf, in_range=rng, label_ok=lab,
                     placed=sum(r['n_placed'] for r in j), styles=styles,
                     fenced=sum(r['fenced'] for r in j))
            lines.append(f'  JSON with an items list {len(j)}/{len(g)} '
                         f'(fenced {d["fenced"]})')
            lines.append(f'  replies with at least one in-range box '
                         f'{len(with_boxes)}/{len(g)}')
            lines.append(f'  items {items}: well-formed {wf}, in range {rng},'
                         f' known label {lab}, usable after parsing '
                         f'{d["placed"]}')
            lines.append(f'  coordinate range used: {styles} (expected '
                         f'{"thousand" if fmt == "box2d" else "pixels"})')
        out['groups'][name] = d
    if conc:
        oks = [c for c in conc if c[0]]
        lat = bench.latency_summary([c[1] for c in conc])
        lines.append(f'== concurrency {len(conc)} at once: answered '
                     f'{len(oks)}/{len(conc)}; {bench.format_latency(lat)}')
        errs = sorted({c[2][:80] for c in conc if not c[0]})
        if errs:
            lines.append(f'  errors: {errs}')
        out['concurrency'] = {'k': len(conc), 'answered': len(oks),
                              'latency': lat, 'errors': errs}
    lines.append('Judge box accuracy on overlays/: the counts above check '
                 'form only.')
    return lines, out


def main() -> int:
    """Run the benchmark; exit 1 on a configuration error."""
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    ap.add_argument('--bag', action='append', default=[])
    ap.add_argument('--truth', action='append', default=[],
                    help='truth.yaml per --bag, in the same order')
    ap.add_argument('--images', default='',
                    help='a folder of images instead of (or with) bags')
    ap.add_argument('--samples', default='',
                    help='a folder written by --export')
    ap.add_argument('--export', default='',
                    help='write the sampled frames and truth here and stop')
    ap.add_argument('--frames', type=int, default=12,
                    help='moments per bag')
    ap.add_argument('--cameras', nargs='+', default=list(ORDER))
    ap.add_argument('--tests', nargs='+', choices=('cell', 'box'),
                    default=['cell', 'box'])
    ap.add_argument('--box-formats', nargs='+', choices=bench.BOX_FORMATS,
                    default=list(bench.BOX_FORMATS))
    ap.add_argument('--sizes', nargs='+', type=parse_size,
                    default=[(MAX_W, MAX_H)])
    ap.add_argument('--quality', type=int, default=90)
    ap.add_argument('--repeat', type=int, default=1)
    ap.add_argument('--timeout', type=float, default=75.0,
                    help='read timeout, s (the lab client uses 75)')
    ap.add_argument('--gap', type=float, default=0.0,
                    help='pause between requests, s')
    ap.add_argument('--concurrency', type=int, default=0,
                    help='also send this many requests at once (0 = off)')
    ap.add_argument('--url', default='', help='default: competition.yaml')
    ap.add_argument('--out', default='')
    ap.add_argument('--dry', action='store_true',
                    help='write the request images only')
    args = ap.parse_args()
    if args.truth and len(args.truth) != len(args.bag):
        print('give one --truth per --bag, or none', file=sys.stderr)
        return 1
    if not (args.bag or args.images or args.samples):
        print('give --bag, --images and/or --samples', file=sys.stderr)
        return 1
    if not args.out and not args.export:
        print('give --out (or --export)', file=sys.stderr)
        return 1

    comp = load_competition(os.path.join(CONFIG, 'competition.yaml'))
    v = comp.vocab
    args.url = args.url or comp.course_vlm_url
    with open(os.path.join(CONFIG, 'prompts.yaml')) as f:
        cell_prompt = vb.build_prompt(yaml.safe_load(f)['cell_prompt'], v)
    labels = sb.box_labels(v.object_labels, v.hazard_labels)

    samples = []
    for i, bag in enumerate(args.bag):
        samples += bag_samples(bag, args.frames,
                               args.truth[i] if args.truth else '',
                               args.cameras)
    if args.images:
        samples += image_samples(args.images)
    if args.samples:
        samples += load_exported(os.path.expanduser(args.samples))
    if not samples:
        print('no frames found', file=sys.stderr)
        return 1
    if args.export:
        folder = os.path.expanduser(args.export)
        n = export_samples(samples, folder)
        print(f'{len(samples)} moments, {n} images written to {folder}')
        return 0
    out_dir = os.path.expanduser(args.out)
    for sub in ('frames', 'overlays'):
        os.makedirs(os.path.join(out_dir, sub), exist_ok=True)
    print(f'{len(samples)} moments')

    health_line = 'not checked (--dry)'
    if not args.dry:
        ok, body = health(args.url, 5.0)
        health_line = f'{"ok" if ok else "FAILED"} {body}'
        print(f'health: {health_line}')
        if not ok:
            print('the course server is not answering /health; is this '
                  'machine on RI_network?', file=sys.stderr)
            return 1
    backend = vb.CourseBackend(args.url, comp.group_id)
    rows = []
    first = None
    sends = 0 if args.dry else args.repeat

    def send(jpeg, prompt):
        if args.gap:
            time.sleep(args.gap)
        return backend.query(jpeg, prompt, args.timeout)

    with open(os.path.join(out_dir, 'replies.jsonl'), 'a',
              encoding='utf-8') as log:
        def record(row):
            rows.append(row)
            log.write(json.dumps(row, ensure_ascii=False) + '\n')
            log.flush()

        for name, views, truth_scene in samples:
            for size in args.sizes:
                tag = f'{size[0]}x{size[1]}'
                if 'cell' in args.tests:
                    ordered = [(c, views[c]) for c in ORDER if c in views] \
                        or list(views.items())
                    (_, img), = mosaic(ordered, 'grid')
                    jpeg, w, h = encode(img, size, args.quality)
                    fname = f'{name}_cell_{tag}.jpg'
                    with open(os.path.join(out_dir, 'frames', fname),
                              'wb') as f:
                        f.write(jpeg)
                    first = first or (jpeg, cell_prompt)
                    for _ in range(sends):
                        r = send(jpeg, cell_prompt)
                        parsed, err, _ = (validate_reply(r.text, v) if r.ok
                                          else (None, r.error, False))
                        record({'test': 'cell', 'format': '', 'size': tag,
                                'image': fname, 'sent': [w, h],
                                'http_ok': r.ok, 'latency_s': r.latency_s,
                                'server_s': r.server_s, 'error': err or '',
                                'valid': parsed is not None,
                                'scene': parsed.scene_type if parsed
                                else None, 'truth_scene': truth_scene,
                                'text': r.text})
                        print(f'cell {name} {tag}: '
                              f'{parsed.scene_type if parsed else err} '
                              f'({r.latency_s:.2f} s)')
                if 'box' not in args.tests:
                    continue
                for cam, img in views.items():
                    jpeg, w, h = encode(img, size, args.quality)
                    fname = f'{name}_{cam}_{tag}.jpg'
                    with open(os.path.join(out_dir, 'frames', fname),
                              'wb') as f:
                        f.write(jpeg)
                    for fmt in args.box_formats:
                        prompt = bench.box_prompt(
                            fmt, v.scene_types, v.object_labels,
                            v.hazard_labels, w, h)
                        for k in range(sends):
                            r = send(jpeg, prompt)
                            rep = bench.analyse_box_reply(
                                r.text if r.ok else '', fmt, w, h,
                                img.shape[1], img.shape[0], labels,
                                v.scene_types)
                            over = f'{name}_{cam}_{tag}_{fmt}_{k}.jpg'
                            cv2.imwrite(os.path.join(out_dir, 'overlays',
                                                     over),
                                        draw(img, rep.items,
                                             f'{fmt} {tag} '
                                             f'{r.latency_s:.1f} s'))
                            record({'test': 'box', 'format': fmt,
                                    'size': tag, 'camera': cam,
                                    'image': fname, 'overlay': over,
                                    'sent': [w, h], 'http_ok': r.ok,
                                    'latency_s': r.latency_s,
                                    'server_s': r.server_s,
                                    'error': r.error or rep.error,
                                    'json_ok': rep.json_ok,
                                    'fenced': rep.fenced,
                                    'n_items': rep.n_items,
                                    'n_wellformed': rep.n_wellformed,
                                    'n_in_range': rep.n_in_range,
                                    'n_label_ok': rep.n_label_ok,
                                    'n_placed': len(rep.items),
                                    'style': rep.style, 'text': r.text})
                            print(f'box {name} {cam} {fmt} {tag}: '
                                  f'{len(rep.items)} boxes, style '
                                  f'{rep.style} ({r.latency_s:.2f} s)'
                                  + (f' {r.error or rep.error}'
                                     if not rep.json_ok else ''))
    if args.dry:
        print(f'request images in {out_dir}/frames')
        return 0
    conc = []
    if args.concurrency > 1 and first is not None:
        print(f'concurrency probe: {args.concurrency} at once')
        conc = run_concurrency(args.url, comp.group_id, first[0], first[1],
                               args.concurrency, args.timeout)
    lines, data = summarise(rows, conc, health_line, args)
    text = '\n'.join(lines)
    print(text)
    with open(os.path.join(out_dir, 'summary.txt'), 'a') as f:
        f.write(text + '\n\n')
    with open(os.path.join(out_dir, 'summary.json'), 'w') as f:
        json.dump(data, f, indent=1)
    return 0


if __name__ == '__main__':
    sys.path.insert(0, HERE)
    sys.exit(main())
