"""
Mock scoring server for the P5 node tests (stdlib only).

Each POST /task_report takes the next scripted reply (the last one repeats);
GET /health answers with health_code. Every request is recorded, and the
largest number of concurrent POSTs is kept, to check one in flight.
"""

import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import List, Optional, Tuple

ACCEPTED = (200, json.dumps({'status': 'accepted', 'group_id': 'group09',
                             'task_id': 'M01',
                             'message': 'Submission recorded'}), 0.0)


def rejected(code: int = 200, reason: str = 'Invalid scene_type'):
    """Return a scripted rejection with its HTTP code."""
    return (code, json.dumps({'status': 'rejected', 'group_id': 'group09',
                              'task_id': 'M01', 'reason': reason}), 0.0)


class MockScoring:
    """Threaded HTTP server on 127.0.0.1 with scripted replies."""

    def __init__(self) -> None:
        """Start on a free port."""
        self.script: List[Tuple[int, str, float]] = [ACCEPTED]
        self.health_code = 200
        self.health_delay_s = 0.0
        self.requests: List[dict] = []
        self.health_requests = 0
        self.max_concurrent = 0
        self._concurrent = 0
        self._lock = threading.Lock()
        mock = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *args):
                pass

            def do_GET(self):
                if self.path != '/health':
                    self._reply(404, '{}')
                    return
                with mock._lock:
                    mock.health_requests += 1
                time.sleep(mock.health_delay_s)
                self._reply(mock.health_code, '{"status": "ok"}')

            def do_POST(self):
                length = int(self.headers.get('Content-Length', 0))
                body = self.rfile.read(length).decode('utf-8')
                with mock._lock:
                    mock._concurrent += 1
                    mock.max_concurrent = max(mock.max_concurrent,
                                              mock._concurrent)
                    i = min(len(mock.requests), len(mock.script) - 1)
                    code, reply, delay = mock.script[i]
                    mock.requests.append({
                        't': time.monotonic(), 'path': self.path,
                        'body': body,
                        'content_type': self.headers.get('Content-Type')})
                try:
                    time.sleep(delay)
                    self._reply(code, reply)
                except (BrokenPipeError, ConnectionResetError):
                    pass
                finally:
                    with mock._lock:
                        mock._concurrent -= 1

            def _reply(self, code, text):
                data = text.encode('utf-8')
                self.send_response(code)
                self.send_header('Content-Type', 'application/json')
                self.send_header('Content-Length', str(len(data)))
                self.end_headers()
                self.wfile.write(data)

        self._server = ThreadingHTTPServer(('127.0.0.1', 0), Handler)
        self._server.daemon_threads = True
        self.port = self._server.server_address[1]
        self.url = f'http://127.0.0.1:{self.port}/task_report'
        self._thread = threading.Thread(target=self._server.serve_forever,
                                        daemon=True)
        self._thread.start()

    def bodies(self, task_id: Optional[str] = None) -> List[dict]:
        """Return the parsed request bodies, optionally of one task."""
        with self._lock:
            out = [json.loads(r['body']) for r in self.requests]
        return [b for b in out if task_id is None or b['task_id'] == task_id]

    def close(self) -> None:
        """Stop the server."""
        self._server.shutdown()
        self._server.server_close()
