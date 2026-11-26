"""
Scoring client node (SPEC_PERCEPTION.md sections 6.6 and 13).

Transport only: turns each TaskSubmission into a booklet payload, validates
it against competition.yaml, and delivers it with core/scoring.py's
DeliveryQueue. HTTP runs on two worker threads, one for submissions (one
request in flight) and one for the health probe, so a hanging probe never
delays a submission and the executor never blocks. Every exchange is
appended to a JSON-lines log in log_dir.
"""

import datetime
import json
import os
import threading
import time
from typing import Any, Dict, Optional
from urllib.parse import urlsplit, urlunsplit

from lite3_interfaces.msg import Report
from lite3_perception_interfaces.msg import TaskStatus, TaskSubmission
from rclpy.node import Node
import requests
from std_msgs.msg import String

from lite3_perception import contract_qos, internal_qos
from lite3_perception.core import scoring
from lite3_perception.core.competition import CompetitionError
from lite3_perception.nodes._competition import load_or_exit
from lite3_perception.nodes._spin import run
from lite3_perception.ros_params import (
    BOOL, DOUBLE, DOUBLE_ARRAY, STRING, declare_typed)

STATUS = {
    'pending': Report.STATUS_PENDING,
    scoring.ACCEPTED: Report.STATUS_ACCEPTED,
    scoring.REJECTED: Report.STATUS_REJECTED,
    scoring.FAILING: Report.STATUS_FAILING,
    'invalid': Report.STATUS_INVALID,
    'dry_run': Report.STATUS_DRY_RUN,
}


def health_url(scoring_url: str) -> str:
    """GET /health on the scoring server's host and port (spec 13.4)."""
    parts = urlsplit(scoring_url)
    return urlunsplit((parts.scheme, parts.netloc, '/health', '', ''))


class ExchangeLog:
    """Append-only JSON-lines log of every request and response."""

    def __init__(self, log_dir: str) -> None:
        """Open a new file named after the start time."""
        path = os.path.expanduser(log_dir)
        os.makedirs(path, exist_ok=True)
        stamp = datetime.datetime.now().strftime('%Y-%m-%d_%H-%M-%S')
        self.path = os.path.join(path, f'scoring_{stamp}.jsonl')
        self._lock = threading.Lock()

    def write(self, kind: str, **fields: Any) -> None:
        """Append one record with a wall-clock time."""
        record = {'t': time.time(), 'kind': kind, **fields}
        with self._lock, open(self.path, 'a', encoding='utf-8') as f:
            f.write(json.dumps(record, ensure_ascii=False) + '\n')


class ScoringClientNode(Node):
    """Deliver task results to the scoring server (transport only)."""

    def __init__(self, **kwargs) -> None:
        """Load the competition file, refuse an unsafe start, start workers."""
        super().__init__('scoring_client', **kwargs)
        self._params = declare_typed(self, {
            'task_submissions_topic': STRING,
            'task_status_topic': STRING,
            'alerts_topic': STRING,
            'competition_path': STRING,
            'timeout_s': DOUBLE,
            'backoff_s': DOUBLE_ARRAY,
            'backoff_max_s': DOUBLE,
            'probe_period_s': DOUBLE,
            'dry_run': BOOL,
            'arena': STRING,
            'log_dir': STRING,
        })
        p = self._params
        self._competition = load_or_exit(self, p['competition_path'])
        group_id = self._competition.group_id
        if not p['dry_run'] and scoring.is_placeholder(group_id):
            self.get_logger().fatal(
                f'group_id is the placeholder {group_id!r} and dry_run is '
                'false: set the registered group ID in competition.yaml, or '
                'run with dry_run true (spec 13.4)')
            raise SystemExit(1)
        arena = p['arena'].strip() or self._competition.scoring_arena
        try:
            self._url = self._competition.scoring_url_for(arena)
        except CompetitionError as e:
            self.get_logger().fatal(
                f'{e}: set arena to one of scoring.urls in competition.yaml')
            raise SystemExit(1) from e
        self._health_url = health_url(self._url)
        self._log = ExchangeLog(p['log_dir'])
        self._queue = scoring.DeliveryQueue(list(p['backoff_s']),
                                            p['backoff_max_s'])
        self._cond = threading.Condition()
        self._stop = threading.Event()
        self._healthy: Optional[bool] = None
        self._session = requests.Session()

        self._status_pub = self.create_publisher(
            TaskStatus, p['task_status_topic'], internal_qos.TASKS)
        self._alerts_pub = self.create_publisher(
            String, p['alerts_topic'], contract_qos.ALERTS)
        self.create_subscription(
            TaskSubmission, p['task_submissions_topic'], self._on_submission,
            internal_qos.TASKS)

        self._workers = [threading.Thread(target=self._send_loop,
                                          name='scoring_send', daemon=True)]
        if not p['dry_run']:
            self._workers.append(threading.Thread(
                target=self._probe_loop, name='scoring_probe', daemon=True))
        for w in self._workers:
            w.start()
        mode = 'DRY RUN, nothing is sent' if p['dry_run'] else self._url
        # "arena=X" is read by the dashboard's status probe.
        self.get_logger().info(
            f'scoring_client started ({mode}); arena={arena or "-"} '
            f'{self._url}; group {group_id}; log {self._log.path}')

    # Submissions (executor thread) -------------------------------------

    def _on_submission(self, msg: TaskSubmission) -> None:
        sub = scoring.Submission(
            task_id=msg.task_id, task_type=msg.task_type,
            scene_type=msg.scene_type, label=msg.label,
            pos=(msg.pos_x, msg.pos_y) if msg.has_pos else None,
            message=msg.message)
        payload = scoring.build_payload(self._competition.group_id, sub)
        errors = scoring.validate_payload(payload, self._competition)
        if errors:
            reason = '; '.join(errors)
            self._log.write('invalid', task_id=msg.task_id, payload=payload,
                            errors=errors)
            self._publish(msg.task_id, 'invalid', payload, 0, reason)
            self._alert(f'scoring: {msg.task_id} INVALID, not sent: {reason}')
            return
        if self._params['dry_run']:
            self._log.write('dry_run', task_id=msg.task_id, payload=payload)
            self._publish(msg.task_id, 'dry_run', payload, 0, 'dry run')
            return
        with self._cond:
            event = self._queue.submit(payload)
            self._cond.notify_all()
        self._publish_event(event)

    # Sending (worker thread) -----------------------------------------------

    def _send_loop(self) -> None:
        while not self._stop.is_set():
            with self._cond:
                now = time.monotonic()
                entry = self._queue.next_due(now)
                if entry is None:
                    ready = self._queue.next_ready_at()
                    wait = 1.0 if ready is None else max(0.0, ready - now)
                    self._cond.wait(min(wait, 1.0))
                    continue
            outcome = self._post(entry)
            with self._cond:
                event = self._queue.finish(outcome, time.monotonic())
                self._cond.notify_all()
            self._publish_event(event)
            if event.status == scoring.REJECTED:
                self._alert(f'scoring: {event.task_id} REJECTED: '
                            f'{event.detail}')

    def _post(self, entry: scoring.Entry) -> scoring.Outcome:
        body = scoring.payload_text(entry.payload)
        self._log.write('request', task_id=entry.task_id,
                        attempt=entry.attempts, url=self._url, body=body)
        start = time.monotonic()
        code, text, error = None, None, ''
        try:
            r = self._session.post(
                self._url, data=body.encode('utf-8'),
                headers={'Content-Type': 'application/json'},
                timeout=self._params['timeout_s'])
            code, text = r.status_code, r.text
        except requests.RequestException as e:
            error = f'{type(e).__name__}: {e}'
        outcome = scoring.parse_response(code, text, error)
        self._log.write('response', task_id=entry.task_id,
                        attempt=entry.attempts, status_code=code, body=text,
                        error=error, elapsed_s=round(time.monotonic() - start,
                                                     3),
                        outcome=outcome.kind, reason=outcome.reason,
                        feedback=outcome.feedback)
        return outcome

    # Health probe (worker thread) ------------------------------------------

    def _probe_loop(self) -> None:
        period = self._params['probe_period_s']
        while not self._stop.is_set():
            with self._cond:
                busy = self._queue.busy()
            if not busy:
                self._probe()
            self._stop.wait(period)

    def _probe(self) -> None:
        code, text, error = None, None, ''
        try:
            r = requests.get(self._health_url,
                             timeout=self._params['timeout_s'])
            code, text = r.status_code, r.text
        except requests.RequestException as e:
            error = f'{type(e).__name__}: {e}'
        healthy = code == 200
        if healthy != self._healthy:
            self._log.write('health', url=self._health_url, status_code=code,
                            body=text, error=error, healthy=healthy)
            # The first result alerts only if it is unhealthy.
            if self._healthy is not None or not healthy:
                state = 'healthy' if healthy else (
                    f'UNHEALTHY ({error or f"HTTP {code}"})')
                self._alert(f'scoring: server {state}')
            else:
                self.get_logger().info('scoring: server healthy')
            self._healthy = healthy

    # Output ----------------------------------------------------------------

    def _publish_event(self, event: scoring.Event) -> None:
        detail = event.detail
        if event.feedback:
            detail = (detail + '; ' if detail else '') + \
                f'practice: {event.feedback}'
        self._publish(event.task_id, event.status, event.payload,
                      event.attempts, detail)

    def _publish(self, task_id: str, status: str, payload: Dict[str, Any],
                 attempts: int, detail: str) -> None:
        msg = TaskStatus()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.task_id = task_id
        msg.status = STATUS[status]
        msg.detail = detail
        msg.attempts = attempts
        msg.payload_json = scoring.payload_text(payload)
        self._status_pub.publish(msg)

    def _alert(self, text: str) -> None:
        self.get_logger().error(text)
        self._alerts_pub.publish(String(data=text))

    def destroy_node(self) -> None:
        """Stop the worker threads before the node goes."""
        self._stop.set()
        with self._cond:
            self._cond.notify_all()
        for w in self._workers:
            w.join(timeout=self._params['timeout_s'] + 1.0)
        super().destroy_node()


def main(args=None) -> None:
    """Run the scoring client."""
    run(ScoringClientNode, args)
