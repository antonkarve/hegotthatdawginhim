"""
Mock VLM servers for the P4 tests (stdlib only).

MockCourse serves POST /analyze (multipart) and GET /health like the
course server (spec 12.1); MockGemini serves POST
/v1beta/models/<model>:generateContent like Gemini (12.2). Each takes
scripted replies per request (the last repeats): ('ok', text),
('slow', seconds, text), ('http', code, body) or ('garbage',). Requests are
recorded with their image size, and the largest number of concurrent
requests is kept.
"""

import base64
import json
import re
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import List

import cv2
import numpy as np

GOOD = ('{"scene_type": "kitchen", "object_labels": ["food"], '
        '"hazard_labels": [], "printed_person_visible": false, '
        '"qr_visible": false, "confidence": 0.9, "evidence": "stove"}')


def _image_size(data: bytes):
    img = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
    return None if img is None else (img.shape[1], img.shape[0])


def _multipart(body: bytes, content_type: str):
    m = re.search(r'boundary=([^;]+)', content_type)
    fields, files = {}, {}
    if not m:
        return fields, files
    boundary = b'--' + m.group(1).strip('"').encode()
    for part in body.split(boundary):
        if b'\r\n\r\n' not in part:
            continue
        head, _, data = part.partition(b'\r\n\r\n')
        data = data.rstrip(b'\r\n-')
        name = re.search(rb'name="([^"]+)"', head)
        if not name:
            continue
        if b'filename=' in head:
            files[name.group(1).decode()] = data
        else:
            fields[name.group(1).decode()] = data.decode('utf-8')
    return fields, files


class _Mock:
    def __init__(self):
        self.script: List[tuple] = [('ok', GOOD)]
        self.health_code = 200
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
                with mock._lock:
                    mock.health_requests += 1
                self._send(mock.health_code, {'status': 'ok'})

            def do_POST(self):
                n = int(self.headers.get('Content-Length', 0))
                body = self.rfile.read(n)
                with mock._lock:
                    mock._concurrent += 1
                    mock.max_concurrent = max(mock.max_concurrent,
                                              mock._concurrent)
                    i = min(len(mock.requests), len(mock.script) - 1)
                    step = mock.script[i]
                    rec = mock.parse(self, body)
                    rec['t'] = time.monotonic()
                    mock.requests.append(rec)
                try:
                    mock.answer(self, step)
                except (BrokenPipeError, ConnectionResetError):
                    pass
                finally:
                    with mock._lock:
                        mock._concurrent -= 1

            def _send(self, code, obj, raw=None):
                data = raw if raw is not None else json.dumps(obj).encode()
                self.send_response(code)
                self.send_header('Content-Type', 'application/json')
                self.send_header('Content-Length', str(len(data)))
                self.end_headers()
                self.wfile.write(data)

        self.Handler = Handler
        self._server = ThreadingHTTPServer(('127.0.0.1', 0), Handler)
        self._server.daemon_threads = True
        self.port = self._server.server_address[1]
        threading.Thread(target=self._server.serve_forever,
                         daemon=True).start()

    def answer(self, h, step):
        kind = step[0]
        if kind == 'slow':
            time.sleep(step[1])
            h._send(200, self.ok_body(step[2]))
        elif kind == 'http':
            h._send(step[1], step[2])
        elif kind == 'garbage':
            h._send(200, None, raw=b'<html>oops</html>')
        else:
            h._send(200, self.ok_body(step[1]))

    def close(self):
        self._server.shutdown()
        self._server.server_close()


class MockCourse(_Mock):
    """The course server's /analyze and /health."""

    def __init__(self):
        super().__init__()
        self.url = f'http://127.0.0.1:{self.port}'

    def parse(self, h, body):
        fields, files = _multipart(body, h.headers.get('Content-Type', ''))
        return {'path': h.path, 'fields': fields,
                'image_size': _image_size(files.get('image', b''))}

    def ok_body(self, text):
        return {'success': True, 'group_id': 'group09', 'request_id': 'x',
                'result': text, 'processing_time_s': 0.01}


class MockGemini(_Mock):
    """Gemini's generateContent."""

    def __init__(self):
        super().__init__()
        self.url = (f'http://127.0.0.1:{self.port}/v1beta/models/'
                    '{model}:generateContent')

    def parse(self, h, body):
        d = json.loads(body)
        parts = d['contents'][0]['parts']
        img = next(p['inlineData'] for p in parts if 'inlineData' in p)
        return {'path': h.path, 'key': h.headers.get('x-goog-api-key'),
                'config': d.get('generationConfig', {}),
                'image_size': _image_size(base64.b64decode(img['data']))}

    def ok_body(self, text):
        return {'candidates': [{'content': {'parts': [{'text': text}]},
                                'finishReason': 'STOP'}],
                'usageMetadata': {'promptTokenCount': 900,
                                  'candidatesTokenCount': 60,
                                  'totalTokenCount': 960}}
