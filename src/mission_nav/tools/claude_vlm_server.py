#!/usr/bin/env python3
"""
Stand-in for the course VLM server, answered by Claude (simulation only).

Speaks the course protocol as perception's CourseBackend uses it
(lite3_perception core/vlm_backends.py): POST /analyze, multipart with
group_id, prompt and image (JPEG); the reply is JSON {"success": true,
"result": "<the model's answer>"}; GET /health answers 200. Each request
is answered by one headless Claude Code run that may only read the image
(no API key on the development machines; the command line uses the
operator's login). Every request is kept under --work for review: the
image, the prompt, the answer, the latency and the cost.

    python3 claude_vlm_server.py --claude <path to the claude binary>
        [--port 8765] [--model claude-opus-5-5] [--work <dir>]

Not for the robot and not for the competition: the course server is the
scored backend. Replies take 5 to 15 s; raise perception's VLM timeout.
"""

import argparse
import cgi
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
import subprocess
import threading
import time

ASK = ('Read the image file {name} in the current directory. Then follow '
       'the instructions below about that image and reply with exactly what '
       'they ask for, nothing else.\n\n{prompt}')


def strip_fences(text: str) -> str:
    """Return the answer without a Markdown code fence around it."""
    t = text.strip()
    if t.startswith('```'):
        t = t.split('\n', 1)[1] if '\n' in t else ''
        if t.rstrip().endswith('```'):
            t = t.rstrip()[:-3]
    return t.strip()


class Shim:
    """Runs Claude for one image and prompt; keeps a record."""

    def __init__(self, claude: str, model: str, work: str,
                 timeout_s: float) -> None:
        """Set the binary, the model and the record directory."""
        self.claude, self.model = claude, model
        self.work, self.timeout_s = work, timeout_s
        self._lock = threading.Lock()
        self._n = 0
        os.makedirs(work, exist_ok=True)

    def ask(self, image: bytes, prompt: str) -> dict:
        """Return {'ok', 'text', 'error', 'latency_s', 'cost_usd', 'dir'}."""
        with self._lock:
            self._n += 1
            n = self._n
        d = os.path.join(self.work, f'{n:04d}')
        os.makedirs(d, exist_ok=True)
        with open(os.path.join(d, 'cell.jpg'), 'wb') as f:
            f.write(image)
        with open(os.path.join(d, 'prompt.txt'), 'w') as f:
            f.write(prompt)
        t0 = time.monotonic()
        out = {'ok': False, 'text': '', 'error': '', 'cost_usd': 0.0,
               'dir': d}
        try:
            r = subprocess.run(
                [self.claude, '-p', ASK.format(name='cell.jpg', prompt=prompt),
                 '--tools', 'Read', '--allowedTools', 'Read',
                 '--no-session-persistence', '--setting-sources', '',
                 '--strict-mcp-config', '--model', self.model,
                 '--output-format', 'json'],
                cwd=d, stdin=subprocess.DEVNULL, capture_output=True,
                text=True, timeout=self.timeout_s)
            body = json.loads(r.stdout)
            if body.get('is_error') or not isinstance(body.get('result'), str):
                out['error'] = str(body.get('result') or body)[:300]
            else:
                out['ok'] = True
                out['text'] = strip_fences(body['result'])
            out['cost_usd'] = float(body.get('total_cost_usd') or 0.0)
        except subprocess.TimeoutExpired:
            out['error'] = f'no answer in {self.timeout_s:.0f} s'
        except (ValueError, OSError) as e:
            out['error'] = f'{type(e).__name__}: {e}'[:300]
        out['latency_s'] = round(time.monotonic() - t0, 2)
        with open(os.path.join(d, 'answer.json'), 'w') as f:
            json.dump(out, f, indent=1)
        with self._lock, open(os.path.join(self.work, 'log.jsonl'), 'a') as f:
            f.write(json.dumps({'n': n, **out}) + '\n')
        return out


def make_handler(shim: Shim):
    """Return the request handler bound to a Shim."""

    class Handler(BaseHTTPRequestHandler):

        def _send(self, code: int, body: dict) -> None:
            data = json.dumps(body).encode()
            self.send_response(code)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self) -> None:  # noqa: N802
            if self.path.rstrip('/') == '/health':
                self._send(200, {'status': 'ok', 'model': shim.model})
            else:
                self._send(404, {'success': False})

        def do_POST(self) -> None:  # noqa: N802
            if self.path.rstrip('/') != '/analyze':
                self._send(404, {'success': False})
                return
            form = cgi.FieldStorage(
                fp=self.rfile, headers=self.headers,
                environ={'REQUEST_METHOD': 'POST',
                         'CONTENT_TYPE': self.headers.get('Content-Type')})
            if 'image' not in form or 'prompt' not in form:
                self._send(400, {'success': False, 'error': {
                    'code': 'bad_request',
                    'message': 'image and prompt are required'}})
                return
            out = shim.ask(form['image'].file.read(),
                           form.getfirst('prompt'))
            if out['ok']:
                self._send(200, {'success': True, 'result': out['text']})
            else:
                self._send(502, {'success': False, 'error': {
                    'code': 'model_error', 'message': out['error']}})

        def log_message(self, fmt: str, *args) -> None:
            print('[claude_vlm_server] ' + fmt % args, flush=True)

    return Handler


def main() -> int:
    """Serve until interrupted."""
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('--claude', required=True,
                    help='path to the Claude Code binary')
    ap.add_argument('--port', type=int, default=8765)
    ap.add_argument('--model', default='claude-opus-5-5')
    ap.add_argument('--work', default='claude_vlm_requests')
    ap.add_argument('--timeout-s', type=float, default=60.0)
    a = ap.parse_args()
    shim = Shim(a.claude, a.model, os.path.abspath(a.work), a.timeout_s)
    server = ThreadingHTTPServer(('127.0.0.1', a.port), make_handler(shim))
    print(f'[claude_vlm_server] port {a.port}, model {a.model}, '
          f'records in {shim.work}', flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
