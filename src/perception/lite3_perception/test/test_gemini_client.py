"""tools/gemini_client.py: the offline labelling tools' Gemini client."""

import os
import sys

import cv2
from mock_vlm import GOOD, MockGemini
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'tools'))
import gemini_client as gc  # noqa: E402

JPEG = cv2.imencode('.jpg', np.full((768, 1024, 3), 90, np.uint8))[1] \
    .tobytes()
SCHEMA = {'type': 'object'}


def test_gemini_request_format_usage_and_key_not_leaked():
    m = MockGemini()
    try:
        be = gc.GeminiBackend('gemini-x', 'SECRET', SCHEMA,
                              'MINIMAL', url=m.url)
        r = be.query(JPEG, 'Describe.', 5.0)
        assert r.ok and r.text == GOOD
        assert r.usage['promptTokenCount'] == 900
        (req,) = m.requests
        assert req['path'] == '/v1beta/models/gemini-x:generateContent'
        assert req['key'] == 'SECRET'
        assert req['config']['responseMimeType'] == 'application/json'
        assert req['config']['thinkingConfig'] == {'thinkingLevel': 'MINIMAL'}
        assert req['image_size'] == (1024, 768)
        m.script = [('http', 429, {'error': {'status': 'RESOURCE_EXHAUSTED',
                                             'message': 'quota'}})]
        r = be.query(JPEG, 'x', 5.0)
        assert not r.ok and 'RESOURCE_EXHAUSTED' in r.error
        assert 'SECRET' not in r.error
    finally:
        m.close()
    # Connection refused: the error names the exception only.
    r = be.query(JPEG, 'x', 1.0)
    assert not r.ok and 'SECRET' not in r.error


def test_gemini_reply_without_text():
    m = MockGemini()
    m.script = [('http', 200, {'candidates': [{'finishReason': 'SAFETY'}]})]
    try:
        r = gc.GeminiBackend('g', 'k', {}, url=m.url).query(JPEG, 'x', 5.0)
        assert not r.ok and 'SAFETY' in r.error
    finally:
        m.close()


def test_cost_estimate_counts_thinking_as_output():
    usage = {'promptTokenCount': 1000000, 'candidatesTokenCount': 500000,
             'thoughtsTokenCount': 500000}
    assert gc.estimate_cost_usd(usage, 0.25, 1.5) == 0.25 + 1.5
