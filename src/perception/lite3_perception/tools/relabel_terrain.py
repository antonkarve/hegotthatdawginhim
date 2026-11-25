#!/usr/bin/env python3
r"""
Split the P8 uneven_terrain labels into slots and other terrain (P8b, task 6).

geom   For walks with a truth.yaml: places every uneven_terrain box of the
       walk's dataset frames on the floor (floor ray through the box's
       bottom centre and through its centre, camera pose from the bag's TF
       and the truth's map -> arena, the walk's side-camera extrinsics) and
       compares the cells with the truth's slots cell. Writes
       <dataset>/p8b_terrain_geom.csv.
ask    Asks Gemini, for every uneven_terrain box, whether it is the slots
       obstacle: one composite image per box (two reference views of the
       slots above, the frame with the box outlined below). Priced into the
       spend ledger; stops before --budget-usd. Resumable. Writes
       <dataset>/p8b_terrain_gemini.jsonl.
boxes  Asks Gemini to box the slots obstacle in walk frames where its
       footprint projects into view (p8b_slots_view.csv, within
       --max-range-m), for slots views the P8 labels never boxed. Priced
       and resumable. Writes <dataset>/p8b_slots_boxes.jsonl.
merge  Combines both sources (core/labels.py terrain_relabel) into
       <dataset>/labels_p8b/ (class 5 = slots; the P8 labels are kept) and
       <dataset>/p8b_review.txt, the images whose decision needs a human.
       Slots boxes from 'boxes' that overlap no box already in the image
       (IoU < 0.3) are added, and their images go to review.

Usage (workspace sourced):
  python3 tools/relabel_terrain.py geom bags/p8_dataset \
      --walk walk_cells_B_2026-11-23 --walk walk_cells_A_2026-11-23 ...
  python3 tools/relabel_terrain.py ask bags/p8_dataset --model gemini-3.5-flash \
      --price-in 0.30 --price-out 2.50 [--limit 30]
  python3 tools/relabel_terrain.py merge bags/p8_dataset
"""

import argparse
import csv
import json
import os
import sys
import time
from collections import defaultdict

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, '..', '..', '..', '..'))
TRUTH_DIR = os.path.join(REPO, 'docs', 'perception', 'truth')
BAGS_DIR = os.path.join(REPO, 'bags')
REFS = [os.path.join(BAGS_DIR, 'refs', 'p8b', n)
        for n in ('slots_top.png', 'slots_oblique.png')]

OLD_CLASSES = ['survivor', 'qr_code', 'curtain', 'stairs', 'uneven_terrain']
NEW_CLASSES = OLD_CLASSES + ['slots']
TERRAIN = OLD_CLASSES.index('uneven_terrain')

CAMERA_TOPICS = {
    'front': ['/camera/color/image_raw/compressed'],
    'left': ['/bag/cam_left/image_raw/compressed',
             '/cam_left/image_raw/compressed'],
    'right': ['/bag/cam_right/image_raw/compressed',
              '/cam_right/image_raw/compressed'],
}
INFO_TOPICS = {'front': '/camera/color/camera_info',
               'left': '/cam_left/camera_info',
               'right': '/cam_right/camera_info'}
OPTICAL = {'front': 'camera_color_optical_frame',
           'left': 'cam_left_optical_frame',
           'right': 'cam_right_optical_frame'}

PROMPT = """\
The top row shows two reference photos of the "slots" obstacle from a robot
competition arena: a raised rectangular frame of OSB wood board with four
long, parallel, recessed troughs (slots) running across it, like a shallow
ladder sunk into the floor. Seen from a low robot camera it looks like a
row of parallel wooden ridges or bars with dark gaps between them.

Other terrain in the same arena is made of the same OSB wood but is NOT
slots: loose blocks or a checkerboard of wooden cubes at different
heights, slanted boards or ramps, rollers, and staircases.

The bottom image is a robot camera frame. Is the object inside the GREEN
box the slots obstacle? Answer "slots" if the boxed object is (or mostly
shows) the slots obstacle, "other" if it is a different terrain prop or not
terrain, and "unsure" if it cannot be told from this view.
"""

SCHEMA = {
    'type': 'object',
    'properties': {
        'answer': {'type': 'string', 'enum': ['slots', 'other', 'unsure']},
        'reason': {'type': 'string'},
    },
    'required': ['answer', 'reason'],
}


def _label_path(dataset: str, file: str, labels_dir: str = 'labels') -> str:
    rel = file[len('images/'):] if file.startswith('images/') else file
    return os.path.join(dataset, labels_dir, os.path.splitext(rel)[0] + '.txt')


def _rows(dataset: str):
    with open(os.path.join(dataset, 'index.csv')) as f:
        return list(csv.DictReader(f))


def terrain_boxes(dataset: str):
    """Yield (row, box index in the label file, Label) for terrain boxes."""
    from lite3_perception.core.labels import from_yolo_lines
    for row in _rows(dataset):
        path = _label_path(dataset, row['file'])
        if not os.path.isfile(path):
            continue
        with open(path) as f:
            lines = [ln for ln in f.read().splitlines() if ln.strip()]
        for i, line in enumerate(lines):
            if line.split()[0] != str(TERRAIN):
                continue
            labs = from_yolo_lines([line], OLD_CLASSES)
            if labs:
                yield row, i, labs[0]


# ---------------------------------------------------------------- geom

def _slots_cells(truth_path: str):
    """Cells whose truth item note or label says slots."""
    import yaml
    with open(truth_path) as f:
        truth = yaml.safe_load(f)
    cells = []
    for key in ('features', 'obstacles'):
        for item in truth.get(key) or []:
            text = f"{item.get('note', '')} {item.get('label', '')}".lower()
            if 'slots' in text and item.get('cell') is not None:
                cells.append(tuple(item['cell']))
    return cells


def cmd_geom(args) -> int:
    """Floor-ray cells of the terrain boxes in the walks with a truth."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import CameraInfo
    from tf2_msgs.msg import TFMessage

    from lite3_perception.core import extrinsics as ex
    from lite3_perception.core.cells import load_cell_pitch, terrain_cell
    from lite3_perception.core.projection import (
        CameraModel, apply_ray, floor_hit, make_transform)
    from lite3_perception.core.tf_tree import StaticTree
    from lite3_perception.core.truth import _parse_arena
    import yaml

    def truth_arena(path):
        with open(path) as f:
            data = yaml.safe_load(f)
        return _parse_arena(data['arena']) if data.get('arena') else None

    pitch = load_cell_pitch(os.path.join(
        REPO, 'src', 'lite3_bringup', 'config', 'arena.yaml'))
    boxes = defaultdict(list)
    for row, i, lab in terrain_boxes(args.dataset):
        if row['bag'] in args.walk:
            key = (row['camera'], round(float(row['t_s']), 2))
            boxes[(row['bag'], key)].append((row, i, lab))
    frames = {}
    for row in _rows(args.dataset):
        if row['bag'] in args.walk:
            frames[(row['bag'], (row['camera'],
                                 round(float(row['t_s']), 2)))] = row
    vpath = os.path.join(args.dataset, 'p8b_slots_view.csv')
    vout = open(vpath, 'w', newline='')
    vw = csv.writer(vout)
    vw.writerow(['file', 'bag', 'camera', 't_s', 'cell', 'range_m',
                 'u1', 'v1', 'u2', 'v2', 'inside'])
    out_path = os.path.join(args.dataset, 'p8b_terrain_geom.csv')
    out = open(out_path, 'w', newline='')
    w = csv.writer(out)
    w.writerow(['file', 'box', 'bag', 'camera', 't_s', 'slots_cells',
                'bottom_x', 'bottom_y', 'bottom_cell', 'centre_x',
                'centre_y', 'centre_cell', 'geom'])
    for walk in args.walk:
        truth_path = os.path.join(TRUTH_DIR, walk, 'truth.yaml')
        slots = _slots_cells(truth_path)
        map_arena = truth_arena(truth_path)
        if map_arena is None:
            print(f'{walk}: no arena in truth.yaml; skipped')
            continue
        arena_map = np.linalg.inv(map_arena)
        bag = os.path.join(BAGS_DIR, walk)
        info = rosbag2_py.Info().read_metadata(bag, '')
        present = {t.topic_metadata.name
                   for t in info.topics_with_message_count if t.message_count}
        topic_cam = {}
        for cam, cands in CAMERA_TOPICS.items():
            topic = next((t for t in cands if t in present), None)
            if topic:
                topic_cam[topic] = cam
        start = info.starting_time.nanoseconds / 1e9
        reader = rosbag2_py.SequentialReader()
        reader.open(rosbag2_py.StorageOptions(
            uri=bag, storage_id=info.storage_identifier),
            rosbag2_py.ConverterOptions('cdr', 'cdr'))
        reader.set_filter(rosbag2_py.StorageFilter(
            topics=list(topic_cam) + list(INFO_TOPICS.values())
            + ['/tf', '/tf_static']))
        tree = StaticTree()
        override = []
        ext_path = os.path.join(TRUTH_DIR, walk, 'extrinsics.yaml')
        if os.path.isfile(ext_path):
            parent, mounts = ex.load(ext_path)
            override = ex.static_frames(parent, mounts)
        models = {}
        placed = n = 0
        while reader.has_next():
            topic, data, t_ns = reader.read_next()
            if topic in ('/tf', '/tf_static'):
                for tf in deserialize_message(data, TFMessage).transforms:
                    tr, q = tf.transform.translation, tf.transform.rotation
                    tree.add(tf.header.frame_id, tf.child_frame_id,
                             make_transform([tr.x, tr.y, tr.z],
                                            [q.x, q.y, q.z, q.w]))
                for sf in override:
                    tree.add(sf.parent, sf.child,
                             make_transform(sf.translation, sf.quaternion))
                continue
            cam_of_info = {v: k for k, v in INFO_TOPICS.items()}
            if topic in cam_of_info:
                cam = cam_of_info[topic]
                if cam not in models:
                    m = deserialize_message(data, CameraInfo)
                    try:
                        models[cam] = CameraModel.from_camera_info(
                            m.width, m.height, m.k, m.d, m.distortion_model)
                    except ValueError:
                        pass
                continue
            cam = topic_cam[topic]
            t = round(t_ns / 1e9 - start, 2)
            frame_row = frames.pop((walk, (cam, t)), None)
            todo = boxes.pop((walk, (cam, t)), None) or []
            if frame_row is None or cam not in models:
                continue
            pose = tree.lookup('map', OPTICAL[cam])
            if pose is not None:
                for cell in slots:
                    view = slots_in_view(models[cam], arena_map @ pose,
                                         cell, pitch, args.slots_half_m,
                                         args.slots_height_m)
                    if view is not None:
                        rng, (u1, v1, u2, v2), inside = view
                        vw.writerow([frame_row['file'], walk, cam,
                                     frame_row['t_s'], f'{cell[0]} {cell[1]}',
                                     f'{rng:.2f}', f'{u1:.0f}', f'{v1:.0f}',
                                     f'{u2:.0f}', f'{v2:.0f}',
                                     f'{inside:.2f}'])
            for row, i, lab in todo:
                n += 1
                hits = []
                for v in (lab.cy + lab.h / 2.0, lab.cy):
                    hit = None
                    if pose is not None:
                        model = models[cam]
                        ray = model.pixel_ray(lab.cx * model.width,
                                              v * model.height)
                        o, d = apply_ray(arena_map @ pose, np.zeros(3), ray)
                        hit = floor_hit(o, d)
                    hits.append(hit)
                cells = [terrain_cell(h, pitch) if h is not None else None
                         for h in hits]
                on_slots = [c is not None and tuple(c) in slots
                            for c in cells]
                geom = ('none' if cells[0] is None else
                        'slots' if any(on_slots) else 'other')
                placed += cells[0] is not None

                def fmt(h, k):
                    return '' if h is None else f'{h[k]:.3f}'

                def fc(c):
                    return '' if c is None else f'{c[0]} {c[1]}'

                w.writerow([row['file'], i, walk, cam, row['t_s'],
                            ';'.join(f'{a} {b}' for a, b in slots),
                            fmt(hits[0], 0), fmt(hits[0], 1), fc(cells[0]),
                            fmt(hits[1], 0), fmt(hits[1], 1), fc(cells[1]),
                            geom])
        matched = n + sum(len(v) for k, v in boxes.items() if k[0] == walk)
        print(f'{walk}: slots cells {slots}; {n} of {matched} terrain boxes '
              f'matched to frames, {placed} placed on the floor')
    out.close()
    vout.close()
    print(f'wrote {out_path} and {vpath}')
    return 0


def slots_in_view(model, t_arena_optical: np.ndarray, cell, pitch: float,
                  half_m: float, height_m: float):
    """
    Where a cell's slots footprint falls in an image, or None.

    Projects the eight corners of a box half_m around the cell centre, from
    the floor to height_m; returns (range from the camera to the cell
    centre, the clipped pixel box (u1, v1, u2, v2), the fraction of the
    unclipped box inside the image). None if any corner is behind the
    camera or the clipped box is empty.
    """
    from lite3_perception.core.cells import cell_centre
    from lite3_perception.core.projection import apply, invert
    cx, cy = cell_centre(cell[0], cell[1], pitch)
    corners = np.array([[cx + sx * half_m, cy + sy * half_m, z]
                        for sx in (-1, 1) for sy in (-1, 1)
                        for z in (0.0, height_m)])
    cam = apply(invert(t_arena_optical), corners)
    if (cam[:, 2] < 0.1).any():
        return None
    uv, _ = model.project(cam)
    u1, v1 = uv.min(axis=0)
    u2, v2 = uv.max(axis=0)
    cu1, cv1 = max(u1, 0.0), max(v1, 0.0)
    cu2, cv2 = min(u2, model.width - 1.0), min(v2, model.height - 1.0)
    if cu2 <= cu1 or cv2 <= cv1:
        return None
    inside = (cu2 - cu1) * (cv2 - cv1) / max((u2 - u1) * (v2 - v1), 1e-6)
    origin = t_arena_optical[:3, 3]
    rng = float(np.hypot(cx - origin[0], cy - origin[1]))
    return rng, (cu1, cv1, cu2, cv2), inside


# ---------------------------------------------------------------- ask

def composite(frame: np.ndarray, lab, refs, width: int = 1024) -> np.ndarray:
    """Stack the reference views above the frame with the box outlined."""
    tiles = []
    for ref in refs:
        h = int(round(ref.shape[0] * (width / 2) / ref.shape[1]))
        tiles.append(cv2.resize(ref, (width // 2, h),
                                interpolation=cv2.INTER_AREA))
    top_h = min(t.shape[0] for t in tiles)
    top = np.hstack([t[:top_h] for t in tiles])
    cv2.putText(top, 'REFERENCE: slots obstacle', (10, 30),
                cv2.FONT_HERSHEY_SIMPLEX, 0.9, (255, 255, 255), 3)
    scale = width / frame.shape[1]
    img = cv2.resize(frame, (width, int(round(frame.shape[0] * scale))),
                     interpolation=cv2.INTER_AREA)
    x1, y1, x2, y2 = lab.corners()
    H, W = img.shape[:2]
    cv2.rectangle(img, (int(x1 * W), int(y1 * H)), (int(x2 * W), int(y2 * H)),
                  (0, 255, 0), 3)
    gap = np.full((12, width, 3), 255, np.uint8)
    return np.vstack([top, gap, img])


def cmd_ask(args) -> int:
    """Two-way Gemini classification of every terrain box."""
    from lite3_perception.core import vlm_backends as vb
    from lite3_perception.core.competition import load_competition
    sys.path.insert(0, HERE)
    from vlm_eval import CONFIG, ledger_total

    comp = load_competition(os.path.join(CONFIG, 'competition.yaml'))
    key = os.environ.get(comp.cloud_vlm.api_key_env, '')
    if not key:
        print(f'set ${comp.cloud_vlm.api_key_env}', file=sys.stderr)
        return 1
    refs = [cv2.imread(p) for p in REFS]
    if any(r is None for r in refs):
        print(f'reference photos missing: {REFS}', file=sys.stderr)
        return 1
    backend = vb.GeminiBackend(args.model, key, SCHEMA, args.thinking_level)
    out_path = os.path.join(args.dataset, 'p8b_terrain_gemini.jsonl')
    done = set()
    if os.path.isfile(out_path):
        with open(out_path) as f:
            for line in f:
                r = json.loads(line)
                if r.get('ok'):
                    done.add((r['file'], r['box']))
    todo = [(row, i, lab) for row, i, lab in terrain_boxes(args.dataset)
            if (row['file'], i) not in done
            and (not args.bags or row['bag'] in args.bags)]
    if args.limit:
        todo = todo[:args.limit]
    spent = ledger_total(args.ledger)
    print(f'{len(todo)} boxes to ask; ledger US${spent:.4f} of '
          f'US${args.budget_usd:.2f}')
    period = 60.0 / args.rpm
    last_call, last_cost, run_cost = 0.0, 0.002, 0.0
    counts = defaultdict(int)
    with open(out_path, 'a') as out:
        for n, (row, i, lab) in enumerate(todo, start=1):
            if spent + last_cost > args.budget_usd:
                print(f'budget: US${spent:.4f} spent; stopping')
                break
            frame = cv2.imread(os.path.join(args.dataset, row['file']))
            if frame is None:
                continue
            jpeg = cv2.imencode('.jpg', composite(frame, lab, refs),
                                [cv2.IMWRITE_JPEG_QUALITY, 88])[1].tobytes()
            reply = None
            for attempt in range(args.retries + 1):
                wait = last_call + period - time.monotonic()
                if wait > 0:
                    time.sleep(wait)
                last_call = time.monotonic()
                reply = backend.query(jpeg, PROMPT, args.timeout)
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
                        'run': 'relabel_terrain'}) + '\n')
                if reply.ok:
                    break
                time.sleep(reply.retry_after_s or min(60.0, 5.0 * 2 ** attempt))
            answer, reason, err = '', '', reply.error if reply else 'no reply'
            if reply is not None and reply.ok:
                try:
                    obj = json.loads(reply.text)
                    answer, reason, err = obj['answer'], obj.get('reason', ''), ''
                except (ValueError, KeyError, TypeError) as e:
                    err = f'bad reply: {type(e).__name__}'
            out.write(json.dumps({'file': row['file'], 'box': i,
                                  'bag': row['bag'], 'camera': row['camera'],
                                  'ok': not err, 'answer': answer,
                                  'reason': reason, 'error': err}) + '\n')
            out.flush()
            counts[answer or 'error'] += 1
            if n % 25 == 0:
                print(f'{n}/{len(todo)}: {dict(counts)}, US${run_cost:.4f}')
    print(f'done: {dict(counts)}; US${run_cost:.4f} this run, ledger '
          f'US${spent:.4f}')
    return 0


BOX_PROMPT = """\
This image is from a camera on a quadruped robot in an indoor robotics
competition arena (grey wall panels on aluminium frames, about 1 m cells).
Find the "slots" obstacle if it is visible: a raised rectangular frame of
OSB wood board, about 1 m long, lying on the floor of one arena cell, with
four long, parallel, recessed troughs (slots) running across it, like a
shallow wooden ladder laid on the floor. From a low camera it looks like a
row of parallel wooden bars or ridges with dark gaps between them.

NOT slots: loose wooden blocks or a checkerboard of wooden cubes, slanted
boards or ramps, rollers, steel staircases, upright wooden wall panels
with hand-hole cut-outs, flat boards or platforms outside the arena.

Return one tight box around the visible part of the slots obstacle (even
if partly hidden or cut off by the image edge), or an empty list if it is
not visible. Coordinates: box_2d = [ymin, xmin, ymax, xmax], each an
integer from 0 to 1000, relative to the image height (y) and width (x).
"""

TERRAIN_BOX_PROMPT = """\
This image is from a camera on a quadruped robot in an indoor robotics
competition arena (grey wall panels on aluminium frames, about 1 m cells).
Find every uneven-terrain obstacle inside the arena: loose wooden blocks or
cubes, slanted OSB boards or ramps, rollers or raised wooden platforms lying
on the arena floor of one cell.

NOT uneven terrain: steel staircases, upright wall panels (with or without
hand-hole cut-outs), people, furniture, boards or objects outside the arena
walls.

Return one tight box around the visible part of each obstacle (even if
partly hidden or cut off by the image edge), or an empty list if none is
visible. Coordinates: box_2d = [ymin, xmin, ymax, xmax], each an integer
from 0 to 1000, relative to the image height (y) and width (x).
"""

BOX_PROMPTS = {'slots': BOX_PROMPT, 'uneven_terrain': TERRAIN_BOX_PROMPT}

BOX_SCHEMA = {
    'type': 'object',
    'properties': {
        'boxes': {'type': 'array', 'items': {
            'type': 'array', 'items': {'type': 'integer'},
            'minItems': 4, 'maxItems': 4}},
    },
    'required': ['boxes'],
}


def cmd_boxes(args) -> int:
    """Gemini slots boxes on walk frames with the slots in view."""
    from lite3_perception.core import vlm_backends as vb
    from lite3_perception.core.competition import load_competition
    from lite3_perception.core.labels import from_box_2d
    sys.path.insert(0, HERE)
    from vlm_eval import CONFIG, ledger_total

    comp = load_competition(os.path.join(CONFIG, 'competition.yaml'))
    key = os.environ.get(comp.cloud_vlm.api_key_env, '')
    if not key:
        print(f'set ${comp.cloud_vlm.api_key_env}', file=sys.stderr)
        return 1
    files, cls_of = [], {}
    if args.missing:
        # Review rows with box 'missing': the class to box on that image.
        with open(args.missing) as f:
            for r in csv.DictReader(f):
                if (r.get('box') or '').strip() == 'missing' and \
                        (r.get('class') or '').strip() in BOX_PROMPTS:
                    files.append(r['file'])
                    cls_of[r['file']] = r['class'].strip()
        out_path = os.path.join(args.dataset, 'p8b_missing_boxes.jsonl')
    else:
        with open(os.path.join(args.dataset, 'p8b_slots_view.csv')) as f:
            for r in csv.DictReader(f):
                if float(r['range_m']) <= args.max_range_m and \
                        r['file'] not in files:
                    files.append(r['file'])
        out_path = os.path.join(args.dataset, 'p8b_slots_boxes.jsonl')
    done = set()
    if os.path.isfile(out_path):
        with open(out_path) as f:
            done = {json.loads(line)['file'] for line in f
                    if json.loads(line).get('ok')}
    todo = [f for f in files if f not in done]
    if args.limit:
        todo = todo[:args.limit]
    backend = vb.GeminiBackend(args.model, key, BOX_SCHEMA,
                               args.thinking_level)
    spent = ledger_total(args.ledger)
    print(f'{len(todo)} frames to ask of {len(files)}; ledger '
          f'US${spent:.4f} of US${args.budget_usd:.2f}')
    period = 60.0 / args.rpm
    last_call, last_cost, run_cost, n_boxes = 0.0, 0.002, 0.0, 0
    with open(out_path, 'a') as out:
        for n, file in enumerate(todo, start=1):
            if spent + last_cost > args.budget_usd:
                print(f'budget: US${spent:.4f} spent; stopping')
                break
            img = cv2.imread(os.path.join(args.dataset, file))
            if img is None:
                continue
            scale = min(1.0, 1280 / max(img.shape[:2]))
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
                cls = cls_of.get(file, 'slots')
                reply = backend.query(jpeg, BOX_PROMPTS[cls], args.timeout)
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
                        'run': 'relabel_terrain_boxes'}) + '\n')
                if reply.ok:
                    break
                time.sleep(reply.retry_after_s or min(60.0, 5.0 * 2 ** attempt))
            boxes, err = [], reply.error if reply else 'no reply'
            if reply is not None and reply.ok:
                try:
                    raw = json.loads(reply.text)['boxes']
                    labs = [from_box_2d(cls_of.get(file, 'slots'), b)
                            for b in raw]
                    boxes = [[lab.cx, lab.cy, lab.w, lab.h]
                             for lab in labs if lab is not None]
                    err = ''
                except (ValueError, KeyError, TypeError) as e:
                    err = f'bad reply: {type(e).__name__}'
            n_boxes += len(boxes)
            out.write(json.dumps({'file': file, 'ok': not err,
                                  'cls': cls_of.get(file, 'slots'),
                                  'boxes': boxes, 'error': err}) + '\n')
            out.flush()
            if n % 25 == 0:
                print(f'{n}/{len(todo)}: {n_boxes} boxes, US${run_cost:.4f}',
                      flush=True)
    print(f'done: {n_boxes} boxes; US${run_cost:.4f} this run, ledger '
          f'US${spent:.4f}')
    return 0


# ---------------------------------------------------------------- merge

def cmd_merge(args) -> int:
    """Write labels_p8b/ and the review list."""
    from lite3_perception.core.labels import (
        from_yolo_lines, iou, Label, terrain_relabel)

    geom = {}
    gpath = os.path.join(args.dataset, 'p8b_terrain_geom.csv')
    if os.path.isfile(gpath):
        with open(gpath) as f:
            for r in csv.DictReader(f):
                geom[(r['file'], int(r['box']))] = r['geom']
    ask = {}
    apath = os.path.join(args.dataset, 'p8b_terrain_gemini.jsonl')
    if os.path.isfile(apath):
        with open(apath) as f:
            for line in f:
                r = json.loads(line)
                if r.get('ok'):
                    ask[(r['file'], r['box'])] = r['answer']
    overrides = {}
    if args.overrides and os.path.isfile(args.overrides):
        with open(args.overrides) as f:
            # Rows left blank keep the automatic answer; a non-numeric box
            # (e.g. 'missing') is a note for a box to add by hand.
            for r in csv.DictReader(f):
                box, cls = (r.get('box') or '').strip(), \
                    (r.get('class') or '').strip()
                if box.isdigit() and cls:
                    overrides[(r['file'], int(box))] = cls
                elif box or cls:
                    print(f'note: {r["file"]} {box} {cls}')
    added = defaultdict(list)
    for name in ('p8b_slots_boxes.jsonl', 'p8b_missing_boxes.jsonl'):
        bpath = os.path.join(args.dataset, name)
        if not os.path.isfile(bpath):
            continue
        with open(bpath) as f:
            for line in f:
                r = json.loads(line)
                if r.get('ok'):
                    added[r['file']] += [Label(r.get('cls', 'slots'), *b)
                                         for b in r['boxes']]
    review, tally = set(), defaultdict(int)
    for row in _rows(args.dataset):
        src = _label_path(args.dataset, row['file'])
        if not os.path.isfile(src):
            continue
        with open(src) as f:
            lines = [ln for ln in f.read().splitlines() if ln.strip()]
        new = []
        for i, line in enumerate(lines):
            parts = line.split()
            if parts[0] == str(TERRAIN):
                k = (row['file'], i)
                cls, needs_review = terrain_relabel(
                    geom.get(k, ''), ask.get(k, ''))
                if k in overrides:
                    cls, needs_review = overrides[k], False
                tally[(cls, needs_review)] += 1
                if needs_review:
                    review.add(row['file'])
                if cls == 'drop':             # not terrain (a wall panel)
                    continue
                parts[0] = str(NEW_CLASSES.index(cls))
            new.append(' '.join(parts))
        have = from_yolo_lines(lines, OLD_CLASSES)
        for lab in added.get(row['file'], []):
            if all(iou(lab, h) < 0.3 for h in have):
                new.append(f'{NEW_CLASSES.index(lab.cls)} {lab.cx:.6f} '
                           f'{lab.cy:.6f} {lab.w:.6f} {lab.h:.6f}')
                have.append(lab)
                tally[(f'{lab.cls} added', True)] += 1
                review.add(row['file'])
        dst = _label_path(args.dataset, row['file'], 'labels_p8b')
        os.makedirs(os.path.dirname(dst), exist_ok=True)
        with open(dst, 'w') as f:
            f.write('\n'.join(new) + ('\n' if new else ''))
    with open(os.path.join(args.dataset, 'p8b_review.txt'), 'w') as f:
        f.write(''.join(p + '\n' for p in sorted(review)))
    for (cls, rv), n in sorted(tally.items()):
        print(f'{cls:15s} review={rv!s:5s} {n}')
    print(f'{len(review)} images to review (p8b_review.txt)')
    return 0


def main() -> int:
    """Run one subcommand."""
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    sub = ap.add_subparsers(dest='cmd', required=True)
    g = sub.add_parser('geom')
    g.add_argument('dataset')
    g.add_argument('--walk', action='append', required=True)
    g.add_argument('--slots-half-m', type=float, default=0.42,
                   help='half-width of the slots footprint (UNVERIFIED)')
    g.add_argument('--slots-height-m', type=float, default=0.12,
                   help='height of the slots frame (UNVERIFIED)')
    a = sub.add_parser('ask')
    a.add_argument('dataset')
    a.add_argument('--model', required=True)
    a.add_argument('--thinking-level', default='MINIMAL')
    a.add_argument('--price-in', type=float, required=True)
    a.add_argument('--price-out', type=float, required=True)
    a.add_argument('--bags', nargs='*', default=[])
    a.add_argument('--limit', type=int, default=0)
    a.add_argument('--rpm', type=float, default=30.0)
    a.add_argument('--timeout', type=float, default=30.0)
    a.add_argument('--retries', type=int, default=3)
    a.add_argument('--budget-usd', type=float, default=5.0)
    a.add_argument('--ledger', default=os.path.expanduser(
        '~/perception_logs/vlm_spend.jsonl'))
    b = sub.add_parser('boxes')
    b.add_argument('dataset')
    b.add_argument('--model', required=True)
    b.add_argument('--thinking-level', default='MINIMAL')
    b.add_argument('--price-in', type=float, required=True)
    b.add_argument('--price-out', type=float, required=True)
    b.add_argument('--max-range-m', type=float, default=4.0)
    b.add_argument('--missing', default='',
                   help='review CSV: box only rows marked missing')
    b.add_argument('--limit', type=int, default=0)
    b.add_argument('--rpm', type=float, default=30.0)
    b.add_argument('--timeout', type=float, default=30.0)
    b.add_argument('--retries', type=int, default=3)
    b.add_argument('--budget-usd', type=float, default=5.0)
    b.add_argument('--ledger', default=os.path.expanduser(
        '~/perception_logs/vlm_spend.jsonl'))
    m = sub.add_parser('merge')
    m.add_argument('dataset')
    m.add_argument('--overrides', default='',
                   help='CSV of file,box,class decided by hand; class is '
                   'slots, uneven_terrain or drop (not terrain)')
    args = ap.parse_args()
    return {'geom': cmd_geom, 'ask': cmd_ask, 'boxes': cmd_boxes,
            'merge': cmd_merge}[args.cmd](args)


if __name__ == '__main__':
    sys.exit(main())
