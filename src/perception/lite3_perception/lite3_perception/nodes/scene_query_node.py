"""
Scene query node (SPEC_PERCEPTION.md sections 6.4 and 12).

The only client of the VLM backends. Every SceneRequest goes to each
configured backend through its own BackendWorker (thread, queue, one
request in flight, timeout and retries, circuit breaker), and each backend
publishes its own SceneResult as soon as it has one. HTTP never runs on the
executor thread.

backend_mode: live (the run), replay (bag tests: recorded replies from
replay_path, logged at WARN; a live run can record its replies for that
with record_path), or disabled (launch tests and bag replays
without a cache: every request fails at once, nothing is sent).

Scene-box requests (10.9: one camera frame, the box prompt) go to
box_backends through their own box_workers workers per backend, so they
never delay cell queries; each reply's boxes are published as a
Detection2DArray on <scene_boxes_topic_prefix>/<camera> with the image
header, in box_width x box_height pixels, for lidar_fusion to place.
Replay answers them from the reply file's box lines by camera and stamp.

A stats line every stats_log_period_s gives each backend's successes,
failures by cause, and the cloud tokens and estimated cost (cloud prices
from the parameters), also totalled since start.
"""

from collections import Counter
import json
import os
import threading
from typing import Dict

import cv2
import numpy as np

from lite3_perception_interfaces.msg import (
    SceneBoxRequest, SceneRequest, SceneResult)
from rclpy.node import Node
from std_msgs.msg import String
from vision_msgs.msg import (
    Detection2D, Detection2DArray, ObjectHypothesisWithPose)
import yaml

from lite3_perception import contract_qos, internal_qos
from lite3_perception.core import scene_boxes as sb
from lite3_perception.core import vlm_backends as vb
from lite3_perception.core.frames import fit
from lite3_perception.core.validation import validate_reply
from lite3_perception.nodes._competition import load_or_exit
from lite3_perception.nodes._spin import run
from lite3_perception.ros_params import (
    DOUBLE, INTEGER, STRING, STRING_ARRAY, declare_typed)

MODES = ('live', 'replay', 'disabled')
MAX_W, MAX_H = 1024, 768          # course server limit (spec 12.1)


def within_limit(jpeg: bytes, quality: int = 90) -> bytes:
    """Return the JPEG, re-encoded smaller if it exceeds 1024 x 768."""
    if not jpeg:
        return jpeg
    try:
        img = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
    except cv2.error:
        return jpeg
    if img is None or (img.shape[1] <= MAX_W and img.shape[0] <= MAX_H):
        return jpeg
    small = fit(img, MAX_W, MAX_H)
    return cv2.imencode('.jpg', small, [cv2.IMWRITE_JPEG_QUALITY,
                                        quality])[1].tobytes()


class SceneQueryNode(Node):
    """The only client of the VLM backends."""

    def __init__(self, **kwargs) -> None:
        """Load prompts and backends; start one worker per backend."""
        super().__init__('scene_query', **kwargs)
        p = self._params = declare_typed(self, {
            'scene_requests_topic': STRING,
            'scene_results_topic': STRING,
            'alerts_topic': STRING,
            'competition_path': STRING,
            'prompts_path': STRING,
            'backends': STRING_ARRAY,
            'backend_mode': STRING,
            'replay_path': STRING,
            'record_path': STRING,
            'max_queue': INTEGER,
            'timeout_s': DOUBLE,
            'retries': INTEGER,
            'fail_limit': INTEGER,
            'course_probe_period_s': DOUBLE,
            'course_connect_timeout_s': DOUBLE,
            'cloud_cooldown_s': DOUBLE,
            'cloud_thinking_level': STRING,
            'cloud_url': STRING,
            'cloud_price_in_per_m': DOUBLE,
            'cloud_price_out_per_m': DOUBLE,
            'stats_log_period_s': DOUBLE,
            'scene_box_requests_topic': STRING,
            'scene_boxes_topic_prefix': STRING,
            'box_backends': STRING_ARRAY,
            'box_workers': INTEGER,
            'box_max_queue': INTEGER,
            'box_timeout_s': DOUBLE,
            'box_replay_tolerance_s': DOUBLE,
        })
        self._competition = comp = load_or_exit(self, p['competition_path'])
        self._record_lock = threading.Lock()
        mode = p['backend_mode']
        if mode not in MODES or set(p['backends']) - {'course', 'cloud'} \
                or set(p['box_backends']) - {'course', 'cloud'}:
            self.get_logger().fatal(
                f'backend_mode must be one of {MODES} and backends a subset '
                'and box_backends subsets of [course, cloud]')
            raise SystemExit(1)
        with open(p['prompts_path'], encoding='utf-8') as f:
            template = yaml.safe_load(f)['cell_prompt']
        if not template.strip():
            self.get_logger().fatal('prompts.yaml: cell_prompt is empty')
            raise SystemExit(1)
        self._prompt = vb.build_prompt(template, comp.vocab)
        self._results_pub = self.create_publisher(
            SceneResult, p['scene_results_topic'], internal_qos.INTERNAL)
        self._alerts_pub = self.create_publisher(
            String, p['alerts_topic'], contract_qos.ALERTS)
        self._workers: Dict[str, vb.BackendWorker] = {}
        self._disabled: Dict[str, str] = {}
        replies = {}
        if mode == 'replay':
            replies = vb.load_replay_file(p['replay_path'])
            self.get_logger().warn(
                f'REPLAY backends from {p["replay_path"]}: no VLM is queried')
        for name in p['backends']:
            if mode == 'disabled':
                self._disabled[name] = 'backend disabled (backend_mode)'
                continue
            backend = self._make_backend(name, mode, replies)
            if backend is None:
                continue
            breaker = (vb.CircuitBreaker(p['fail_limit'], 'probe',
                                         p['course_probe_period_s'])
                       if name == 'course' else
                       vb.CircuitBreaker(p['fail_limit'], 'cooldown',
                                         p['cloud_cooldown_s']))
            self._workers[name] = vb.BackendWorker(
                backend, self._prompt, p['timeout_s'], p['retries'],
                p['max_queue'], breaker, self._on_result, self._on_breaker)
        self._start_box_workers(mode, p['box_backends'])
        self._lock = threading.Lock()
        self._stats = {n: Counter() for n in p['backends']}
        self._cost_total_usd = 0.0
        self.create_timer(p['stats_log_period_s'], self._log_stats)
        self.create_subscription(SceneRequest, p['scene_requests_topic'],
                                 self._on_request, internal_qos.INTERNAL)
        if p['scene_box_requests_topic']:
            self.create_subscription(
                SceneBoxRequest, p['scene_box_requests_topic'],
                self._on_box_request, internal_qos.INTERNAL)
        self.get_logger().info(
            f'scene_query started ({mode}): ' + ', '.join(
                f'{n} {"on" if n in self._workers else "off"}'
                for n in p['backends']) + '; scene boxes: ' + (', '.join(
                    f'{n} x{len(w)}' for n, w in self._box_workers.items())
                    or 'off'))

    def _start_box_workers(self, mode: str, names) -> None:
        p, comp = self._params, self._competition
        v = comp.vocab
        self._box_prompt = sb.build_box_prompt(
            v.scene_types, v.object_labels, v.hazard_labels)
        self._box_labels = sb.box_labels(v.object_labels, v.hazard_labels)
        self._box_pubs: Dict[str, object] = {}
        self._box_workers: Dict[str, list] = {}
        self._box_next = 0
        if mode == 'disabled' or not p['scene_box_requests_topic']:
            return
        replies = vb.load_box_replay(p['replay_path']) \
            if mode == 'replay' else {}
        schema = sb.box_schema(v.scene_types, v.object_labels,
                               v.hazard_labels)
        for name in names:
            workers = []
            for _ in range(max(1, p['box_workers'])):
                if mode == 'replay':
                    backend = vb.BoxReplayBackend(
                        name, replies.get(name, {}),
                        p['box_replay_tolerance_s'])
                elif name == 'course':
                    backend = vb.CourseBackend(
                        comp.course_vlm_url, comp.group_id,
                        p['course_connect_timeout_s'])
                else:
                    key = os.environ.get(comp.cloud_vlm.api_key_env, '')
                    if not key:
                        break
                    backend = vb.GeminiBackend(
                        comp.cloud_vlm.model, key, schema,
                        p['cloud_thinking_level'],
                        p['cloud_url'] or vb.GEMINI_URL)
                breaker = vb.CircuitBreaker(p['fail_limit'], 'cooldown',
                                            p['cloud_cooldown_s'])
                workers.append(vb.BackendWorker(
                    backend, self._box_prompt, p['box_timeout_s'], 0,
                    p['box_max_queue'], breaker, self._on_box_result,
                    self._on_breaker))
            if workers:
                self._box_workers[name] = workers

    def _make_backend(self, name, mode, replies):
        p, comp = self._params, self._competition
        if mode == 'replay':
            return vb.ReplayBackend(name, replies.get(name, {}))
        if name == 'course':
            return vb.CourseBackend(comp.course_vlm_url, comp.group_id,
                                    p['course_connect_timeout_s'])
        key = os.environ.get(comp.cloud_vlm.api_key_env, '')
        if not key:
            self._disabled[name] = (f'no API key in '
                                    f'${comp.cloud_vlm.api_key_env}')
            self._alert(f'scene_query: cloud backend off: '
                        f'{self._disabled[name]}')
            return None
        return vb.GeminiBackend(
            comp.cloud_vlm.model, key, vb.response_schema(comp.vocab),
            p['cloud_thinking_level'], p['cloud_url'] or vb.GEMINI_URL)

    # Executor thread -----------------------------------------------------

    def _on_request(self, msg: SceneRequest) -> None:
        jpeg = within_limit(bytes(msg.image.data))
        cell = (msg.cell_x, msg.cell_y)
        for name in self._params['backends']:
            if name in self._disabled:
                self._publish(msg.request_id, cell, name, msg.header,
                              vb.RawReply(False,
                                          error=self._disabled[name]), 0)
                continue
            self._workers[name].submit(vb.Job(msg.request_id, cell, jpeg,
                                              msg.header))

    def _on_box_request(self, msg: SceneBoxRequest) -> None:
        if not self._box_workers:
            return
        jpeg = bytes(msg.image.data)
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        meta = (msg.header, msg.camera, msg.box_width, msg.box_height)
        self._box_next += 1
        for name, workers in self._box_workers.items():
            w = workers[self._box_next % len(workers)]
            # The course server takes at most 1024 x 768 (12.1).
            w.submit(vb.Job(msg.request_id, (msg.camera, stamp),
                            within_limit(jpeg) if name == 'course' else jpeg,
                            meta))

    # Worker threads ------------------------------------------------------

    def _on_box_result(self, result: vb.Result) -> None:
        job = result.job
        header, camera, width, height = job.meta
        reply = result.reply
        self._record_box(result)
        self._count(f'{result.backend} boxes', reply.ok, reply.error,
                    reply.usage, result.backend == 'cloud')
        if not reply.ok:
            self.get_logger().get_child(f'{result.backend}_boxes').warn(
                f'{result.backend} box request {job.request_id} {camera}: '
                f'{reply.error}', throttle_duration_sec=5.0)
            return
        items = sb.parse_items(reply.text, width, height, self._box_labels,
                               self._competition.vocab.scene_types)
        out = Detection2DArray(header=header)
        for it in items:
            d = Detection2D(header=header)
            d.bbox.center.position.x = it.cx
            d.bbox.center.position.y = it.cy
            d.bbox.size_x = it.w
            d.bbox.size_y = it.h
            hyp = ObjectHypothesisWithPose()
            hyp.hypothesis.class_id = sb.class_name(it)
            hyp.hypothesis.score = 1.0
            d.results.append(hyp)
            out.detections.append(d)
        if not out.detections:
            return
        with self._lock:
            pub = self._box_pubs.get(camera)
            if pub is None:
                pub = self._box_pubs[camera] = self.create_publisher(
                    Detection2DArray,
                    f'{self._params["scene_boxes_topic_prefix"]}/{camera}',
                    internal_qos.INTERNAL)
        pub.publish(out)

    def _record_box(self, result: vb.Result) -> None:
        path = self._params['record_path']
        if not path or self._params['backend_mode'] != 'live':
            return
        camera, stamp = result.job.cell
        line = json.dumps({'kind': 'box', 'backend': result.backend,
                           'camera': camera, 'stamp': round(stamp, 6),
                           'ok': result.reply.ok, 'text': result.reply.text,
                           'error': result.reply.error,
                           'latency_s': result.reply.latency_s})
        with self._record_lock, open(path, 'a', encoding='utf-8') as f:
            f.write(line + '\n')

    def _on_result(self, result: vb.Result) -> None:
        job = result.job
        self._record(result)
        self._publish(job.request_id, job.cell, result.backend, job.meta,
                      result.reply, result.attempts)

    def _record(self, result: vb.Result) -> None:
        """Append a live reply to record_path, in the replay file format."""
        path = self._params['record_path']
        if not path or self._params['backend_mode'] != 'live':
            return
        line = json.dumps({'backend': result.backend,
                           'cell': list(result.job.cell),
                           'ok': result.reply.ok, 'text': result.reply.text,
                           'error': result.reply.error,
                           'latency_s': result.reply.latency_s})
        with self._record_lock, open(path, 'a', encoding='utf-8') as f:
            f.write(line + '\n')

    def _publish(self, request_id, cell, backend, header, reply, attempts):
        out = SceneResult()
        out.header.stamp = header.stamp if header is not None else \
            self.get_clock().now().to_msg()
        out.request_id = request_id
        out.backend = backend
        out.cell_x, out.cell_y = cell
        out.latency_s = float(reply.latency_s)
        out.raw_json = reply.text
        out.scene_type = 'none'
        if not reply.ok:
            out.success = False
            out.error = reply.error
        else:
            parsed, err, fenced = validate_reply(reply.text,
                                                 self._competition.vocab)
            if fenced:
                self.get_logger().info(
                    f'{backend}: reply wrapped in a code fence, unwrapped')
            if parsed is None:
                out.success = False
                out.error = f'invalid reply: {err}'
            else:
                out.success = True
                out.scene_type = parsed.scene_type
                out.object_labels = list(parsed.object_labels)
                out.hazard_labels = list(parsed.hazard_labels)
                out.printed_person_visible = parsed.printed_person_visible
                out.qr_visible = parsed.qr_visible
                out.confidence = parsed.confidence
                out.evidence = parsed.evidence
        self._count(backend, out.success, out.error, reply.usage,
                    backend == 'cloud')
        if not out.success:
            # One logger per backend, so one backend's failures cannot
            # throttle away another's.
            self.get_logger().get_child(backend).warn(
                f'{backend} request {request_id} cell {cell}: {out.error} '
                f'(attempts {attempts})', throttle_duration_sec=2.0)
        self._results_pub.publish(out)

    def _count(self, backend: str, ok: bool, error: str, usage,
               cloud: bool) -> None:
        cost = vb.estimate_cost_usd(
            usage or {}, self._params['cloud_price_in_per_m'],
            self._params['cloud_price_out_per_m']) if cloud else 0.0
        with self._lock:
            c = self._stats.setdefault(backend, Counter())
            if ok:
                c['ok'] += 1
            else:
                c['failed: ' + (error.split(':')[0][:40] or '?')] += 1
            for k, v in (usage or {}).items():
                if k in ('promptTokenCount', 'candidatesTokenCount',
                         'thoughtsTokenCount'):
                    c[k] += int(v)
            c['cost_microusd'] += int(round(cost * 1e6))
            self._cost_total_usd += cost

    def _log_stats(self) -> None:
        with self._lock:
            stats = {n: dict(c) for n, c in self._stats.items()}
            total = self._cost_total_usd
            for c in self._stats.values():
                c.clear()
        parts = []
        for name, c in stats.items():
            cost = c.pop('cost_microusd', 0) / 1e6
            tokens = ' '.join(f'{k[:-10]} {c.pop(k)}' for k in sorted(c)
                              if k.endswith('TokenCount'))
            text = ', '.join(f'{k} {v}' for k, v in sorted(c.items())) \
                or 'idle'
            if name.startswith('cloud'):
                text += f' (tokens {tokens or "0"}; US${cost:.4f})'
            parts.append(f'{name}: {text}')
        self.get_logger().info('scene_query: ' + '; '.join(parts) +
                               f'; cloud since start US${total:.4f}')

    def _on_breaker(self, backend: str, change: str) -> None:
        self._alert(f'scene_query: {backend} circuit breaker {change}')

    def _alert(self, text: str) -> None:
        self.get_logger().error(text)
        self._alerts_pub.publish(String(data=text))

    def destroy_node(self) -> None:
        """Stop the workers."""
        for w in getattr(self, '_workers', {}).values():
            w.close()
        for workers in getattr(self, '_box_workers', {}).values():
            for w in workers:
                w.close()
        super().destroy_node()


def main(args=None) -> None:
    """Run the scene query node."""
    run(SceneQueryNode, args)


if __name__ == '__main__':
    main()
