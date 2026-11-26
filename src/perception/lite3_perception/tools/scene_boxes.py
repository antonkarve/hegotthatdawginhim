#!/usr/bin/env python3
r"""
Compare VLM boxes placed by lidar with the per-cell prompt (experiment).

Scene evidence as boxes (core/scene_boxes.py) against the current cell
prompt credited to the robot's cell.

query  samples each --cameras every --period s of bag time (inside the
       truth's pose window), sends each frame to the course VLM server
       with the prompts in --kinds (the box prompt in --box-format, the
       cell prompt of config/prompts.yaml), scaled to fit 1024 x 768,
       and appends to <out>/replies.jsonl (a rerun skips answered
       frames). One query at a time, starts at least --gap s apart; a
       429 cooldown refusal is resent (core/vlm_bench.py). Box answers
       are stored as box_2d for inject and score, the answer as sent in
       raw_text. --keys sends only listed frames (keys depend on
       --period).
inject (a ROS node, started by run) publishes the boxes of each sampled
       frame on /perception/detections/<camera> when that image is
       played, with the image header, as the detector does; lidar_fusion
       places them like detector boxes.
run    plays the bag through perception with inject running and writes
       the located records to <out>/located.jsonl.
score  compares both methods per cell against truth.yaml and writes
       <out>/score.txt.

Usage (workspace sourced, on RI_network):
  python3 tools/scene_boxes.py query bags/walk_cells_B_2026-11-23 \
      --truth docs/perception/truth/walk_cells_B_2026-11-23/truth.yaml \
      --out ~/perception_logs/scene_boxes_B [--period 1.0]
  python3 tools/scene_boxes.py run   <bag> --truth <truth> --out <out>
  python3 tools/scene_boxes.py score <bag> --truth <truth> --out <out>
"""

import argparse
import json
import os
import subprocess
import sys
import time

import cv2
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import CompressedImage
from tf2_msgs.msg import TFMessage
import yaml

from lite3_perception.core import scene_boxes as sb
from lite3_perception.core import vlm_backends as vb
from lite3_perception.core import vlm_bench as bench
from lite3_perception.core.cells import point_target_cell, snap
from lite3_perception.core.competition import load_competition
from lite3_perception.core.frames import fit
from lite3_perception.core.images import decode_compressed, ImageDecodeError
from lite3_perception.core.projection import make_transform
from lite3_perception.core.tf_tree import StaticTree
from lite3_perception.core.truth import load_truth
from lite3_perception.core.validation import validate_reply

HERE = os.path.dirname(os.path.abspath(__file__))
CONFIG = os.path.join(HERE, '..', 'config')
PITCH = 1.02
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


def _setup(args):
    comp = load_competition(os.path.join(CONFIG, 'competition.yaml'))
    truth = load_truth(args.truth, comp.vocab,
                       [t.task_id for t in comp.tasks])
    with open(os.path.join(CONFIG, 'perception.yaml')) as f:
        params = yaml.safe_load(f)
    return comp, truth, params


def _valid(truth, t: float) -> bool:
    if not truth.pose_valid_s:
        return True
    lo, hi = truth.pose_valid_s
    return t >= lo and (hi is None or t <= hi)


def sample_frames(bag: str, truth, period: float, out_dir: str,
                  cameras=None, keys=None):
    """
    Yield one dict per sampled frame, with the robot's arena pose.

    With keys, only frames whose key is listed are written and yielded;
    the others still advance the sampling, so keys match a run with the
    same period.
    """
    info = rosbag2_py.Info().read_metadata(bag, '')
    present = {t.topic_metadata.name for t in info.topics_with_message_count
               if t.message_count}
    topic_cam = {}
    for cam, cands in CAMERA_TOPICS.items():
        if cameras and cam not in cameras:
            continue
        topic = next((t for t in cands if t in present), None)
        if topic:
            topic_cam[topic] = cam
    start = info.starting_time.nanoseconds / 1e9
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag,
                                          storage_id=info.storage_identifier),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    reader.set_filter(rosbag2_py.StorageFilter(
        topics=list(topic_cam) + ['/tf', '/tf_static']))
    tree = StaticTree()
    map_arena_inv = np.linalg.inv(truth.arena) if truth.arena is not None \
        else None
    next_t = {c: 0.0 for c in topic_cam.values()}
    os.makedirs(out_dir, exist_ok=True)
    while reader.has_next():
        topic, data, t_ns = reader.read_next()
        if topic in ('/tf', '/tf_static'):
            for tf in deserialize_message(data, TFMessage).transforms:
                tr, q = tf.transform.translation, tf.transform.rotation
                tree.add(tf.header.frame_id, tf.child_frame_id,
                         make_transform([tr.x, tr.y, tr.z],
                                        [q.x, q.y, q.z, q.w]))
            continue
        cam = topic_cam[topic]
        t = t_ns / 1e9 - start
        if t < next_t[cam] or not _valid(truth, t):
            continue
        frame = 'map' if map_arena_inv is not None else 'arena'
        if frame not in tree.frames() or 'base_link' not in tree.frames():
            continue
        pose = tree.lookup(frame, 'base_link')
        if pose is None:
            continue
        if map_arena_inv is not None:
            pose = map_arena_inv @ pose
        msg = deserialize_message(data, CompressedImage)
        try:
            img = decode_compressed(bytes(msg.data))
        except ImageDecodeError:
            continue
        next_t[cam] = t + period
        key = f'{cam}_{t:07.2f}'
        if keys is not None and key not in keys:
            continue
        path = os.path.join(out_dir, key + '.jpg')
        cv2.imwrite(path, img, [cv2.IMWRITE_JPEG_QUALITY, 90])
        x, y = float(pose[0, 3]), float(pose[1, 3])
        yield {'key': key, 'camera': cam, 'topic': topic, 't': round(t, 3),
               'sec': msg.header.stamp.sec,
               'nanosec': msg.header.stamp.nanosec,
               'width': img.shape[1], 'height': img.shape[0],
               'robot_xy': [round(x, 3), round(y, 3)],
               'robot_cell': list(snap((x, y), PITCH)), 'image': path}


def cmd_query(args) -> int:
    """Sample frames and query the box and/or cell prompt, paced."""
    comp, truth, _ = _setup(args)
    v = comp.vocab
    with open(os.path.join(CONFIG, 'prompts.yaml')) as f:
        cell_prompt = vb.build_prompt(yaml.safe_load(f)['cell_prompt'], v)
    labels = sb.box_labels(v.object_labels, v.hazard_labels)
    backend = vb.CourseBackend(args.url or comp.course_vlm_url,
                               comp.group_id)
    pacer = bench.Pacer(args.gap)
    os.makedirs(args.out, exist_ok=True)
    keys = None
    if args.keys:
        with open(args.keys) as f:
            keys = {line.strip() for line in f if line.strip()}
    frames = [f for f in sample_frames(args.bag, truth, args.period,
                                       os.path.join(args.out, 'frames'),
                                       args.cameras, keys)]
    if keys is not None and len(frames) != len(keys):
        print(f'{len(keys) - len(frames)} listed keys not found in the bag '
              '(different --period?)', file=sys.stderr)
    jobs = [(fr, k) for fr in frames for k in args.kinds]
    print(f'{len(frames)} frames sampled; {len(jobs)} queries, one at a '
          f'time, starts at least {args.gap:g} s apart', flush=True)
    path = os.path.join(args.out, 'replies.jsonl')
    done = set()
    if os.path.isfile(path):
        done = {(r['key'], r['kind']) for r in map(json.loads, open(path))
                if r.get('ok')}
    t0 = time.monotonic()
    with open(path, 'a') as out:
        for i, (frame, kind) in enumerate(jobs):
            if (frame['key'], kind) in done:
                continue
            # Boxes are relative to the image (0-1000 or pixels of the
            # image as sent), so scaling to the server's limit is safe.
            img = fit(cv2.imread(frame['image']), 1024, 768)
            h, w = img.shape[:2]
            jpeg = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY,
                                              90])[1].tobytes()
            prompt = cell_prompt if kind == 'cell' else bench.box_prompt(
                args.box_format, v.scene_types, v.object_labels,
                v.hazard_labels, w, h)
            reply, refused = bench.query_paced(backend, jpeg, prompt,
                                               args.timeout, pacer)
            row = dict(frame, kind=kind, ok=reply.ok, text=reply.text,
                       error=reply.error, latency_s=reply.latency_s,
                       server_s=reply.server_s, refused_429=refused,
                       box_format=args.box_format if kind == 'box' else '',
                       sent=[w, h])
            if kind == 'box' and reply.ok:
                # inject and score read box_2d; keep the raw answer.
                rep = bench.analyse_box_reply(
                    reply.text, args.box_format, w, h, frame['width'],
                    frame['height'], labels, v.scene_types)
                row.update(raw_text=reply.text, json_ok=rep.json_ok,
                           text=json.dumps({'items': rep.box2d_items}))
            out.write(json.dumps(row) + '\n')
            out.flush()
            print(f'{i + 1}/{len(jobs)} {frame["key"]} {kind}: '
                  f'{"ok" if reply.ok else reply.error} '
                  f'({reply.latency_s:.1f} s'
                  f'{f", {refused} x 429" if refused else ""}; '
                  f'{(time.monotonic() - t0) / 60:.1f} min)', flush=True)
    return 0


def load_rows(out: str, kind: str):
    """Return the replies of one kind from <out>/replies.jsonl."""
    with open(os.path.join(out, 'replies.jsonl')) as f:
        return [r for r in map(json.loads, f) if r['kind'] == kind]


def cmd_inject(args) -> int:
    """ROS node: publish the stored boxes when their image is played."""
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo
    from vision_msgs.msg import (Detection2D, Detection2DArray,
                                 ObjectHypothesisWithPose)
    comp = load_competition(os.path.join(CONFIG, 'competition.yaml'))
    v = comp.vocab
    labels = list(v.object_labels) + list(v.hazard_labels) + [sb.PERSON,
                                                              sb.PROP]
    boxes = {}
    for r in load_rows(args.out, 'box'):
        items = sb.parse_items(r['text'], r['width'], r['height'], labels,
                               v.scene_types) if r['ok'] else []
        boxes[(r['topic'], r['sec'], r['nanosec'])] = (r['camera'], items,
                                                       r['width'],
                                                       r['height'])
    rclpy.init()
    node = rclpy.create_node('scene_boxes_inject')
    pubs = {c: node.create_publisher(Detection2DArray,
                                     f'/perception/detections/{c}', 10)
            for c in CAMERA_TOPICS}
    info = {}
    sent = [0, 0]

    def on_info(cam):
        def cb(msg):
            info[cam] = (msg.width, msg.height)
        return cb

    def on_image(topic):
        def cb(msg):
            hit = boxes.get((topic, msg.header.stamp.sec,
                             msg.header.stamp.nanosec))
            if hit is None:
                return
            cam, items, w, h = hit
            iw, ih = info.get(cam, (w, h))
            sx, sy = iw / w, ih / h
            out = Detection2DArray(header=msg.header)
            for it in items:
                d = Detection2D(header=msg.header)
                d.bbox.center.position.x = it.cx * sx
                d.bbox.center.position.y = it.cy * sy
                d.bbox.size_x = it.w * sx
                d.bbox.size_y = it.h * sy
                hyp = ObjectHypothesisWithPose()
                hyp.hypothesis.class_id = sb.class_name(it)
                hyp.hypothesis.score = 1.0
                d.results.append(hyp)
                out.detections.append(d)
            if out.detections:
                pubs[cam].publish(out)
                sent[0] += 1
                sent[1] += len(out.detections)
        return cb

    for cam, cands in CAMERA_TOPICS.items():
        for topic in cands:
            node.create_subscription(CompressedImage, topic, on_image(topic),
                                     qos_profile_sensor_data)
        node.create_subscription(CameraInfo, INFO_TOPICS[cam], on_info(cam),
                                 qos_profile_sensor_data)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    print(f'inject: {sent[0]} frames, {sent[1]} boxes', flush=True)
    return 0


def cmd_run(args) -> int:
    """Replay the bag through perception with the boxes injected."""
    from lite3_perception.replay import (replay_bag, save_records,
                                         walk_extrinsics)
    _, truth, _ = _setup(args)
    log = open(os.path.join(args.out, 'inject.log'), 'w')
    inject = subprocess.Popen([sys.executable, os.path.abspath(__file__),
                               'inject', args.bag, '--truth', args.truth,
                               '--out', args.out],
                              stdout=log, stderr=subprocess.STDOUT)
    try:
        time.sleep(3.0)
        records, _ = replay_bag(
            args.bag, truth.arena,
            launch_log=os.path.join(args.out, 'replay.launch.log'),
            extrinsics=walk_extrinsics(args.truth))
    finally:
        inject.send_signal(2)
        inject.wait(timeout=15)
    mine = [r for r in records if sb.split_class(r.class_name)]
    save_records(os.path.join(args.out, 'located.jsonl'), mine)
    print(f'{len(mine)} located VLM boxes '
          f'({sum(r.has_position for r in mine)} with a position)')
    return 0


def cmd_score(args) -> int:
    """Compare both methods per cell against truth.yaml."""
    from lite3_perception.replay import load_records
    comp, truth, params = _setup(args)
    v = comp.vocab
    rp = params['reporter']['ros__parameters']
    lines = []

    def say(s=''):
        print(s)
        lines.append(s)

    cell_frames, robot_cells = [], set()
    n_ok = 0
    for r in load_rows(args.out, 'cell'):
        robot_cells.add(tuple(r['robot_cell']))
        parsed, _, _ = validate_reply(r['text'], v) if r['ok'] else \
            (None, '', False)
        if parsed is None or parsed.confidence < rp['vlm_min_conf']:
            continue
        n_ok += 1
        labels = list(parsed.object_labels) + list(parsed.hazard_labels) \
            + (['survivor'] if parsed.printed_person_visible else [])
        cell_frames.append((r['key'], tuple(r['robot_cell']),
                            parsed.scene_type, labels))
    base = sb.accumulate(cell_frames)

    recs = load_records(os.path.join(args.out, 'located.jsonl'))
    box_frames, unplaced, rejected = [], 0, 0
    for r in recs:
        label, scene = sb.split_class(r.class_name)
        if not r.has_position:
            unplaced += 1
            continue
        if not r.valid and not args.keep_rejected:
            rejected += 1
            continue
        if label == sb.PERSON or args.depth_bias < 0:
            cell = point_target_cell(r.position, r.camera_position, PITCH,
                                     rp['cell_margin_threshold_m'],
                                     rp['cell_bias_m'])
        else:
            cell = sb.away_cell(r.position, r.camera_position, PITCH,
                                args.depth_bias)
        if args.max_range > 0 and r.range_m > args.max_range:
            continue
        if args.boundary_margin > 0 and label != sb.PERSON and min(
                abs(v - round(v / PITCH) * PITCH) for v in r.position[:2]) \
                > PITCH / 2 - args.boundary_margin:
            continue
        lab = ['survivor'] if label == sb.PERSON else \
            ([] if label == sb.PROP else [label])
        box_frames.append(((r.camera, r.t), cell, scene, lab,
                           r.camera_position))
    boxes = sb.accumulate(box_frames)
    both = sb.accumulate(cell_frames + box_frames)

    maps = {name: sb.resolve(ev_map, args.min_frames, args.min_views,
                             args.view_sep, args.unique)
            for name, ev_map in (('cell prompt', base), ('boxes', boxes),
                                 ('combined', both))}

    say(f'placement: depth bias {args.depth_bias:g} m (negative: the '
        f'survivor margin rule), max range {args.max_range:g} m (0: none), '
        f'boundary margin {args.boundary_margin:g} m, min views '
        f'{args.min_views} ({args.view_sep:g} m apart; box votes only), '
        f'min frames {args.min_frames}, unique scenes {args.unique}')
    say(f'{args.out}: {len(load_rows(args.out, "cell"))} frames, '
        f'{n_ok} cell answers counted (confidence >= '
        f'{rp["vlm_min_conf"]}); {len(recs)} boxes located, {unplaced} '
        f'without a position, {rejected} rejected (seen through)')
    expect = {}
    for c, cell in truth.cells.items():
        want = set(cell.get('objects', [])) | set(cell.get('hazards', []))
        if cell.get('survivors'):
            want.add('survivor')
        expect[tuple(c)] = (cell.get('scene', 'none'), want)
    for task in truth.tasks.values():
        if task.get('cell') and task.get('label'):
            expect.setdefault(tuple(task['cell']), ('none', set()))[1].add(
                task['label'])
    say()
    say('scene cells (robot entered = a sampled frame from inside it):')
    for cell, (scene, want) in sorted(expect.items()):
        if scene == 'none':
            continue
        b, x = base.get(cell, sb.CellEvidence()), boxes.get(
            cell, sb.CellEvidence())
        say(f'  {cell} {scene}{"" if cell in robot_cells else " (never entered)"}:')
        for name, ev in (('cell prompt', b), ('boxes', x),
                         ('combined', both.get(cell, sb.CellEvidence()))):
            got = {k for k in ev.labels}
            say(f'    {name:11s}: leading {maps[name].get(cell) or "-":13s} '
                f'scenes {dict(ev.scenes)}; labels found '
                f'{sorted(want & got)} of {sorted(want)}')
    say()
    say('cells that are not scene cells, with a leading scene:')
    for name, ev_map in (('cell prompt', base), ('boxes', boxes),
                         ('combined', both)):
        wrong = {c: (s, ev_map[c].scenes[s]) for c, s in maps[name].items()
                 if expect.get(c, ('none',))[0] == 'none'}
        say(f'  {name}: {wrong}')
    say()
    say('scene cells whose leading scene is right / wrong / missing:')
    for name, ev_map in (('cell prompt', base), ('boxes', boxes),
                         ('combined', both)):
        right = wrong = missing = 0
        for cell, (scene, _) in expect.items():
            if scene == 'none':
                continue
            lead_s = maps[name].get(cell, '')
            right += lead_s == scene
            wrong += bool(lead_s) and lead_s != scene
            missing += not lead_s
        say(f'  {name}: {right} / {wrong} / {missing}')
    name = (f'score_bias{args.depth_bias:g}_range{args.max_range:g}'
            f'_margin{args.boundary_margin:g}'
            f'{f"_views{args.min_views}sep{args.view_sep:g}" if args.min_views > 1 else ""}'
            f'{f"_frames{args.min_frames}" if args.min_frames > 1 else ""}'
            f'{f"_unique-{args.unique}" if args.unique != "off" else ""}'
            f'{"_keep" if args.keep_rejected else ""}.txt')
    with open(os.path.join(args.out, name), 'w') as f:
        f.write('\n'.join(lines) + '\n')
    return 0


def main() -> int:
    """Dispatch the subcommand."""
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    ap.add_argument('cmd', choices=('query', 'inject', 'run', 'score'))
    ap.add_argument('bag')
    ap.add_argument('--truth', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--period', type=float, default=1.0)
    ap.add_argument('--depth-bias', type=float, default=-1.0,
                    help='score: move scene items this far away from the '
                    'camera before snapping (negative: survivor rule)')
    ap.add_argument('--boundary-margin', type=float, default=0.0,
                    help='score: ignore scene items placed this close to a '
                    'cell boundary (m)')
    ap.add_argument('--keep-rejected', action='store_true',
                    help='score: count boxes lidar_fusion rejected')
    ap.add_argument('--max-range', type=float, default=0.0,
                    help='score: ignore boxes placed further than this (m)')
    ap.add_argument('--min-views', type=int, default=1,
                    help='score: a leading scene needs this many camera '
                    'positions --view-sep apart')
    ap.add_argument('--view-sep', type=float, default=0.5)
    ap.add_argument('--min-frames', type=int, default=1,
                    help='score: votes a scene needs in a cell')
    ap.add_argument('--unique', choices=sb.UNIQUE_MODES, default='off',
                    help='score: each scene type at most once in the arena')
    ap.add_argument('--cameras', nargs='+', default=[],
                    choices=tuple(CAMERA_TOPICS), help='query: default all')
    ap.add_argument('--kinds', nargs='+', default=['box', 'cell'],
                    choices=('box', 'cell'), help='query: prompts to send')
    ap.add_argument('--box-format', default='box2d',
                    choices=bench.BOX_FORMATS)
    ap.add_argument('--gap', type=float, default=2.5,
                    help='query: least time between request starts, s')
    ap.add_argument('--url', default='', help='query: default '
                    'competition.yaml')
    ap.add_argument('--keys', default='', help='query: only the frames '
                    'listed in this file, one key per line (e.g. '
                    'front_0007.01)')
    ap.add_argument('--timeout', type=float, default=20.0)
    args = ap.parse_args()
    args.out = os.path.expanduser(args.out)
    return {'query': cmd_query, 'inject': cmd_inject, 'run': cmd_run,
            'score': cmd_score}[args.cmd](args)


if __name__ == '__main__':
    sys.exit(main())
