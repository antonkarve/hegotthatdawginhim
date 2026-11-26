#!/usr/bin/env python3
r"""
Evaluate the course VLM server on a walk's cells (P4 task 8, V3).

For every stop in truth.yaml (optionally only some kinds), takes each
camera's frame nearest the middle of the stop, builds the request images
with core/frames.mosaic (--layout grid or per_camera), sends them to the
course server, validates each reply, and compares it with the stop cell's truth
(scene, objects, hazards, printed survivor). The robot's cell is the
queried cell, as in the reporter (10.1).

Output folder: mosaics/*.jpg, replies.jsonl (one line per request: backend,
cell, ok, text, latency_s; the file is also the replay cache for
scene_query's replay mode), summary.txt.

The course server is the only VLM allowed for scene understanding (rule
update, 2026-11-26) and is reachable only on RI_network.

Usage (workspace sourced):
  python3 tools/vlm_eval.py bags/walk_cells_A_<date> \
      --truth docs/perception/truth/walk_cells_A_<date>/truth.yaml \
      --layout grid --out ~/perception_logs/vlm/<run> \
      [--kinds scene_pass survivor]
"""

import argparse
import json
import os
import statistics
import sys

import cv2
import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import CompressedImage
import yaml

from lite3_perception.core import vlm_backends as vb
from lite3_perception.core.competition import load_competition
from lite3_perception.core.frames import mosaic
from lite3_perception.core.images import decode_compressed
from lite3_perception.core.truth import load_truth
from lite3_perception.core.validation import validate_reply

CONFIG = os.path.join(os.path.dirname(os.path.dirname(
    os.path.abspath(__file__))), 'config')
TOPICS = {
    'left': ['/bag/cam_left/image_raw/compressed',
             '/cam_left/image_raw/compressed'],
    'front': ['/camera/color/image_raw/compressed'],
    'right': ['/bag/cam_right/image_raw/compressed',
              '/cam_right/image_raw/compressed'],
}
ORDER = ('left', 'front', 'right')


def frames_at(bag, times):
    """{time: {camera: BGR image}}, each the frame nearest that time."""
    info = rosbag2_py.Info().read_metadata(bag, '')
    present = {t.topic_metadata.name for t in info.topics_with_message_count
               if t.message_count}
    topic_cam = {}
    for cam, cands in TOPICS.items():
        topic = next((t for t in cands if t in present), None)
        if topic:
            topic_cam[topic] = cam
    start = info.starting_time.nanoseconds / 1e9
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag,
                                          storage_id=info.storage_identifier),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(topic_cam)))
    best = {t: {} for t in times}         # t -> cam -> (dt, data)
    last = max(times) + 1.0
    while reader.has_next():
        topic, data, t_ns = reader.read_next()
        t = t_ns / 1e9 - start
        if t > last:
            break
        cam = topic_cam[topic]
        for target in times:
            dt = abs(t - target)
            if dt < 0.5 and (cam not in best[target]
                             or dt < best[target][cam][0]):
                best[target][cam] = (dt, data)
    out = {}
    for target, cams in best.items():
        out[target] = {c: decode_compressed(bytes(deserialize_message(
            d, CompressedImage).data)) for c, (_, d) in cams.items()}
    return out


def cell_truth(truth, cell):
    """(scene, objects, hazards, printed survivor) of a cell."""
    entry = truth.cells.get(tuple(cell))
    if entry is None:
        return 'none', set(), set(), False
    return (entry.get('scene', 'none'), set(entry.get('objects') or []),
            set(entry.get('hazards') or []),
            bool(entry.get('survivors')))


def main() -> int:
    """Run the evaluation; exit 1 on a configuration error."""
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    ap.add_argument('bag')
    ap.add_argument('--truth', required=True)
    ap.add_argument('--layout', choices=('grid', 'per_camera'),
                    default='grid')
    ap.add_argument('--kinds', nargs='*', default=[],
                    help='only stops with one of these kinds')
    ap.add_argument('--until', type=float, default=0.0,
                    help='only stops ending before this bag time')
    ap.add_argument('--repeat', type=int, default=1,
                    help='queries per request image')
    ap.add_argument('--out', required=True)
    ap.add_argument('--timeout', type=float, default=20.0)
    ap.add_argument('--prompts', default=os.path.join(CONFIG, 'prompts.yaml'),
                    help='prompts.yaml to use (prompt comparisons)')
    ap.add_argument('--dry', action='store_true',
                    help='build and save the mosaics, send nothing')
    args = ap.parse_args()

    comp = load_competition(os.path.join(CONFIG, 'competition.yaml'))
    truth = load_truth(args.truth, comp.vocab)
    with open(args.prompts) as f:
        prompt = vb.build_prompt(yaml.safe_load(f)['cell_prompt'],
                                 comp.vocab)
    if not args.dry:
        backend = vb.CourseBackend(comp.course_vlm_url, comp.group_id)
    stops = [s for s in truth.stops
             if (not args.kinds or set(s.kinds) & set(args.kinds))
             and (not args.until or s.t[1] <= args.until)]
    times = [(s.t[0] + s.t[1]) / 2.0 for s in stops]
    print(f'{len(stops)} stops; reading frames')
    frames = frames_at(args.bag, times)
    os.makedirs(os.path.join(args.out, 'mosaics'), exist_ok=True)
    replies_path = os.path.join(args.out, 'replies.jsonl')
    rows, latencies = [], []
    with open(replies_path, 'a', encoding='utf-8') as out:
        for stop, t in zip(stops, times):
            views = [(c, frames[t][c]) for c in ORDER if c in frames[t]]
            truth_cell = cell_truth(truth, stop.cell)
            for i, (cams, img) in enumerate(mosaic(views, args.layout)):
                name = (f'{stop.t[0]:06.1f}s_cell{stop.cell[0]}_'
                        f'{stop.cell[1]}_{"-".join(cams)}.jpg')
                jpeg = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY,
                                                  90])[1].tobytes()
                with open(os.path.join(args.out, 'mosaics', name), 'wb') as f:
                    f.write(jpeg)
                if args.dry:
                    continue
                for _ in range(args.repeat):
                    reply = backend.query(jpeg, prompt, args.timeout)
                    parsed, err, fenced = (validate_reply(reply.text,
                                                          comp.vocab)
                                           if reply.ok else
                                           (None, reply.error, False))
                    row = {
                        'backend': 'course',
                        'layout': args.layout, 'stop_t': list(stop.t),
                        'cell': list(stop.cell), 'cameras': cams,
                        'image': name, 'ok': parsed is not None,
                        'text': reply.text, 'error': err,
                        'fenced': fenced, 'latency_s': reply.latency_s,
                        'truth': {'scene': truth_cell[0],
                                  'objects': sorted(truth_cell[1]),
                                  'hazards': sorted(truth_cell[2]),
                                  'survivor': truth_cell[3]}}
                    out.write(json.dumps(row, ensure_ascii=False) + '\n')
                    out.flush()
                    rows.append((row, parsed))
                    latencies.append(reply.latency_s)
                    got = (f'{parsed.scene_type} {list(parsed.object_labels)}'
                           f' {list(parsed.hazard_labels)} person '
                           f'{parsed.printed_person_visible} conf '
                           f'{parsed.confidence:.2f}' if parsed else
                           f'NO ANSWER: {err}')
                    print(f'{stop.t[0]:6.1f}s cell {stop.cell} {cams}: '
                          f'truth {truth_cell[0]} -> {got} '
                          f'({reply.latency_s:.1f} s)')
    if args.dry:
        print(f'mosaics in {args.out}/mosaics')
        return 0
    lines = [f'backend course layout {args.layout}; {len(rows)} queries']
    if rows:
        valid = [(r, p) for r, p in rows if p is not None]
        lines.append(f'valid {len(valid)}/{len(rows)} '
                     f'({100 * len(valid) / len(rows):.0f}%)')
        lat = sorted(latencies)
        lines.append(f'latency median {statistics.median(lat):.2f} s, '
                     f'p95 {lat[min(len(lat) - 1, int(0.95 * len(lat)))]:.2f}'
                     ' s')
        if valid:
            scene = sum(p.scene_type == r['truth']['scene'] for r, p in valid)
            objs = sum(set(p.object_labels) == set(r['truth']['objects'])
                       for r, p in valid)
            haz = sum(set(p.hazard_labels) == set(r['truth']['hazards'])
                      for r, p in valid)
            person = sum(p.printed_person_visible == r['truth']['survivor']
                         for r, p in valid)
            n = len(valid)
            lines.append(f'scene {scene}/{n}, objects {objs}/{n}, hazards '
                         f'{haz}/{n}, printed person {person}/{n} (exact)')
    text = '\n'.join(lines)
    print(text)
    with open(os.path.join(args.out, 'summary.txt'), 'a') as f:
        f.write(text + '\n')
    return 0


if __name__ == '__main__':
    sys.exit(main())
