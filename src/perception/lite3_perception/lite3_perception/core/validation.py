"""
VLM reply validation (spec 12.3).

ROS-free. A reply is "no answer" unless it is one JSON object with exactly
the seven fields of 10.3, a scene from the list or "none", labels from
their lists, booleans where booleans are due, and a confidence in 0..1.
A reply wrapped in a single Markdown code fence is unwrapped first (Anton,
2026-11-21); the caller logs that it happened.
"""

import json
import math
import re
from dataclasses import dataclass
from typing import Optional, Tuple

from lite3_perception.core.competition import Vocab

FIELDS = ('scene_type', 'object_labels', 'hazard_labels',
          'printed_person_visible', 'qr_visible', 'confidence', 'evidence')
NONE_SCENE = 'none'
_FENCE = re.compile(r'^\s*```[a-zA-Z0-9_-]*\s*\n(.*?)\n?\s*```\s*$', re.S)


@dataclass(frozen=True)
class SceneReply:
    """A valid reply."""

    scene_type: str
    object_labels: Tuple[str, ...]
    hazard_labels: Tuple[str, ...]
    printed_person_visible: bool
    qr_visible: bool
    confidence: float
    evidence: str


def unwrap_fence(text: str) -> Tuple[str, bool]:
    """Strip one surrounding Markdown code fence; return (text, unwrapped)."""
    m = _FENCE.match(text)
    if m is None:
        return text, False
    return m.group(1), True


def _labels(value, allowed, name):
    if not isinstance(value, list) or not all(isinstance(v, str)
                                              for v in value):
        return None, f'{name} must be a list of strings'
    bad = [v for v in value if v not in allowed]
    if bad:
        return None, f'{name} not in the list: {bad}'
    # Keep order, drop repeats.
    return tuple(dict.fromkeys(value)), ''


def validate_reply(text: str, vocab: Vocab
                   ) -> Tuple[Optional[SceneReply], str, bool]:
    """
    Validate one reply; return (reply or None, error, fence unwrapped).

    error is '' for a valid reply.
    """
    body, unwrapped = unwrap_fence(text or '')
    try:
        data = json.loads(body)
    except ValueError as e:
        return None, f'not valid JSON: {e}', unwrapped
    if not isinstance(data, dict):
        return None, 'not a JSON object', unwrapped
    missing = [f for f in FIELDS if f not in data]
    if missing:
        return None, f'missing fields {missing}', unwrapped
    extra = sorted(set(data) - set(FIELDS))
    if extra:
        return None, f'unknown fields {extra}', unwrapped
    scene = data['scene_type']
    if scene not in vocab.scene_types and scene != NONE_SCENE:
        return None, f'scene_type {scene!r} not in the list', unwrapped
    objects, err = _labels(data['object_labels'], vocab.object_labels,
                           'object_labels')
    if err:
        return None, err, unwrapped
    hazards, err = _labels(data['hazard_labels'], vocab.hazard_labels,
                           'hazard_labels')
    if err:
        return None, err, unwrapped
    for key in ('printed_person_visible', 'qr_visible'):
        if not isinstance(data[key], bool):
            return None, f'{key} must be true or false', unwrapped
    conf = data['confidence']
    if isinstance(conf, bool) or not isinstance(conf, (int, float)) or \
            not math.isfinite(conf) or not 0.0 <= conf <= 1.0:
        return None, 'confidence must be a number in 0..1', unwrapped
    if not isinstance(data['evidence'], str):
        return None, 'evidence must be a string', unwrapped
    return SceneReply(scene, objects, hazards, data['printed_person_visible'],
                      data['qr_visible'], float(conf),
                      data['evidence']), '', unwrapped
