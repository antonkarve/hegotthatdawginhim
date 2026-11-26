"""
Gemini client for the offline detector-labelling tools only.

Used by tools/gemini_label.py and tools/relabel_terrain.py on a dev machine
to label training frames. Under the rule update of 2026-11-26 only the
course server may be used for scene understanding, so nothing on the robot
imports this module: the scene_query node has no Gemini backend.
The API key comes from the environment (API_KEY_ENV) and is never logged.
"""

import base64
import json
import os
import time
from typing import Any, Dict, Optional

import requests

from lite3_perception.core.vlm_backends import RawReply, _retry_after

GEMINI_URL = ('https://generativelanguage.googleapis.com/v1beta/models/'
              '{model}:generateContent')
API_KEY_ENV = 'CLOUD_VLM_API_KEY'


class GeminiBackend:
    """Gemini generateContent over REST with JSON output."""

    name = 'gemini'

    def __init__(self, model: str, api_key: str, schema: Dict[str, Any],
                 thinking_level: str = '', url: str = GEMINI_URL,
                 session: Optional[requests.Session] = None) -> None:
        """Set the model; api_key is kept private and never logged."""
        self.model = model
        self._key = api_key
        self._schema = schema
        self._thinking = thinking_level
        self._url = url.format(model=model)
        self._http = session or requests.Session()

    def body(self, jpeg: bytes, prompt: str) -> Dict[str, Any]:
        """Return the request body: prompt text and the inline JPEG."""
        config: Dict[str, Any] = {'responseMimeType': 'application/json',
                                  'responseJsonSchema': self._schema}
        if self._thinking:
            config['thinkingConfig'] = {'thinkingLevel': self._thinking}
        return {'contents': [{'role': 'user', 'parts': [
            {'text': prompt},
            {'inlineData': {'mimeType': 'image/jpeg',
                            'data': base64.b64encode(jpeg).decode('ascii')}},
        ]}], 'generationConfig': config}

    def query(self, jpeg: bytes, prompt: str, timeout_s: float) -> RawReply:
        """Send one image and prompt; return the reply text or the error."""
        t0 = time.monotonic()
        try:
            r = self._http.post(self._url, json=self.body(jpeg, prompt),
                                headers={'x-goog-api-key': self._key},
                                timeout=timeout_s)
        except requests.RequestException as e:
            # Never include the request (it carries the key) in errors.
            return RawReply(False, error=type(e).__name__,
                            latency_s=time.monotonic() - t0)
        latency = time.monotonic() - t0
        try:
            body = r.json()
        except ValueError:
            body = None
        if r.status_code != 200 or not isinstance(body, dict):
            msg = ''
            if isinstance(body, dict) and isinstance(body.get('error'), dict):
                msg = str(body['error'].get('status', '')) + ': ' + str(
                    body['error'].get('message', ''))[:200]
            return RawReply(False, error=f'HTTP {r.status_code} {msg}'.strip(),
                            latency_s=latency,
                            retry_after_s=_retry_after(r.headers))
        usage = {k: int(v) for k, v in body.get('usageMetadata', {}).items()
                 if isinstance(v, int)}
        try:
            cand = body['candidates'][0]
            parts = cand['content']['parts']
            text = ''.join(p.get('text', '') for p in parts
                           if not p.get('thought'))
        except (KeyError, IndexError, TypeError):
            reason = ''
            if isinstance(body.get('candidates'), list) and body['candidates']:
                reason = str(body['candidates'][0].get('finishReason', ''))
            return RawReply(False, error=f'no text in reply {reason}'.strip(),
                            latency_s=latency, usage=usage)
        return RawReply(True, text=text, latency_s=latency, usage=usage)

    def healthy(self, timeout_s: float) -> bool:
        """Not used: the cloud breaker uses a cooldown instead of a probe."""
        return True


def estimate_cost_usd(usage: Dict[str, int], price_in_per_m: float,
                      price_out_per_m: float) -> float:
    """Cost of one Gemini call from its usageMetadata (output incl. thinking)."""
    tokens_in = usage.get('promptTokenCount', 0)
    tokens_out = usage.get('candidatesTokenCount', 0) + \
        usage.get('thoughtsTokenCount', 0)
    return (tokens_in * price_in_per_m + tokens_out * price_out_per_m) / 1e6


def ledger_total(path: str) -> float:
    """Spend so far in the ledger (USD)."""
    if not os.path.isfile(path):
        return 0.0
    with open(path) as f:
        return sum(json.loads(line)['cost_usd'] for line in f
                   if line.strip())
