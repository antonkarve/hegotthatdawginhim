#!/usr/bin/env python3
r"""
Scan a walk's QR stops offline and export QR fixtures (P3 task 3).

For every stop in truth.yaml with a QR code in view, decodes each frame of
the cameras that see it (full frame, 1x, as the qr_reader scan) and prints
per stop and camera: frames, frames decoded, texts, and undecoded finds.
With --out, writes for each (code, camera) up to --per-code frames that
decoded, as the whole JPEG frame and as a crop around the code, plus an
expected.yaml listing each file's text. A person checks the files before
they become test fixtures.

Usage (workspace sourced):
  python3 tools/qr_fixtures.py bags/walk_cells_A_<date> \
      --truth docs/perception/truth/walk_cells_A_<date>/truth.yaml \
      [--out test/fixtures/qr] [--per-code 2]
"""

import argparse
import collections
import os
import sys
import time

import cv2
import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import CompressedImage
import yaml

from lite3_perception.core.competition import load_competition
from lite3_perception.core.images import decode_compressed
from lite3_perception.core.qr_decode import crop_box, decode
from lite3_perception.core.truth import load_truth

CONFIG = os.path.join(os.path.dirname(os.path.dirname(
    os.path.abspath(__file__))), 'config')
TOPICS = {
    'left': ['/bag/cam_left/image_raw/compressed',
             '/cam_left/image_raw/compressed'],
    'front': ['/camera/color/image_raw/compressed'],
    'right': ['/bag/cam_right/image_raw/compressed',
              '/cam_right/image_raw/compressed'],
}


def main() -> int:
    """Scan, print, optionally export."""
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    parser.add_argument('bag')
    parser.add_argument('--truth', required=True)
    parser.add_argument('--out', default='')
    parser.add_argument('--per-code', type=int, default=2)
    parser.add_argument('--with-errors', action='store_true',
                        help='also count codes found but not decoded')
    args = parser.parse_args()

    comp = load_competition(os.path.join(CONFIG, 'competition.yaml'))
    truth = load_truth(args.truth, comp.vocab)
    texts = {i: it['text'] for i, it in truth.items.items()
             if it['list'] == 'qr_codes'}
    windows = []        # (t0, t1, camera, code ids)
    for stop in truth.stops:
        by_cam = collections.defaultdict(list)
        for seen in stop.in_view:
            if seen.id in texts:
                by_cam[seen.camera].append(seen.id)
        for cam, ids in by_cam.items():
            windows.append((stop.t[0], stop.t[1], cam, ids))
    if not windows:
        print('no QR codes in view at any stop', file=sys.stderr)
        return 1

    info = rosbag2_py.Info().read_metadata(args.bag, '')
    present = {t.topic_metadata.name for t in info.topics_with_message_count
               if t.message_count}
    topic_cam = {}
    for cam, cands in TOPICS.items():
        topic = next((t for t in cands if t in present), None)
        if topic:
            topic_cam[topic] = cam
    start = info.starting_time.nanoseconds / 1e9
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=args.bag,
                                          storage_id=info.storage_identifier),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(topic_cam)))
    end_t = max(w[1] for w in windows)

    stats = collections.defaultdict(lambda: {
        'frames': 0, 'decoded': 0, 'texts': collections.Counter(),
        'undecoded': 0, 'ms': []})
    exported = collections.Counter()
    expected = {}
    if args.out:
        os.makedirs(args.out, exist_ok=True)
    while reader.has_next():
        topic, data, t_ns = reader.read_next()
        t = t_ns / 1e9 - start
        if t > end_t:
            break
        cam = topic_cam[topic]
        hits = [w for w in windows if w[0] <= t <= w[1] and w[2] == cam]
        if not hits:
            continue
        msg = deserialize_message(data, CompressedImage)
        img = decode_compressed(bytes(msg.data))
        t0 = time.perf_counter()
        found = decode(img, args.with_errors)
        ms = 1000 * (time.perf_counter() - t0)
        for w in hits:
            s = stats[(w[0], w[1], cam)]
            s['frames'] += 1
            s['ms'].append(ms)
            s['undecoded'] += found.undecoded
            if found.results:
                s['decoded'] += 1
            for r in found.results:
                s['texts'][r.text] += 1
                ids = [i for i in w[3] if texts[i] == r.text]
                if not args.out or not ids:
                    continue
                key = (ids[0], cam)
                if exported[key] >= args.per_code:
                    continue
                exported[key] += 1
                base = f'{ids[0]}_{cam}_{t:06.1f}s'
                cv2.imwrite(os.path.join(args.out, base + '_frame.jpg'),
                            img, [cv2.IMWRITE_JPEG_QUALITY, 90])
                win = crop_box(img.shape, r.bbox, 1.0)
                x0, y0, x1, y1 = win
                cv2.imwrite(os.path.join(args.out, base + '_crop.png'),
                            img[y0:y1, x0:x1])
                expected[base + '_frame.jpg'] = r.text
                expected[base + '_crop.png'] = r.text

    known = set(texts.values())
    for (t0, t1, cam), s in sorted(stats.items()):
        ids = next(w[3] for w in windows if (w[0], w[1], w[2]) ==
                   (t0, t1, cam))
        wrong = {k: v for k, v in s['texts'].items() if k not in known}
        ms = sorted(s['ms'])
        print(f'{t0:6.1f}-{t1:6.1f} s {cam:5s} codes {ids}: '
              f'{s["decoded"]}/{s["frames"]} frames decoded, texts '
              f'{dict(s["texts"])}, undecoded finds {s["undecoded"]}, '
              f'median {ms[len(ms) // 2]:.1f} ms'
              + (f'  WRONG {wrong}' if wrong else ''))
    if args.out:
        with open(os.path.join(args.out, 'expected.yaml'), 'w') as f:
            yaml.safe_dump(expected, f, sort_keys=True, allow_unicode=True)
        print(f'exported {len(expected)} files to {args.out}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
