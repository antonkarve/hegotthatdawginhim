"""
Scene names in QR messages (spec 11.2, from_qr survivor tasks).

ROS-free. The synonyms come from competition.yaml (scene_synonyms), so a
message like "My friend is in the market." names the market. Matching is
case-insensitive and on whole words; spaces and underscores in a synonym
match either, so "cleaning room" and "cleaning_room" are the same.
"""

import re
from typing import Mapping, Optional, Sequence


def _pattern(synonym: str) -> 're.Pattern':
    words = re.split(r'[\s_]+', synonym.strip().lower())
    body = r'[\s_]+'.join(re.escape(w) for w in words if w)
    return re.compile(r'(?<![a-z0-9])' + body + r'(?![a-z0-9])')


def scene_in_message(text: str,
                     synonyms: Mapping[str, Sequence[str]]) -> Optional[str]:
    """
    Return the first scene named in the text, by position; None if none.

    A scene's own name always counts as a synonym. At the same position the
    longer match wins ("cleaning room" over a scene called "room").
    """
    lowered = text.lower()
    best = None             # (start, -length, scene)
    for scene, names in synonyms.items():
        for name in {scene, *names}:
            m = _pattern(name).search(lowered)
            if m is None:
                continue
            key = (m.start(), -(m.end() - m.start()), scene)
            if best is None or key < best:
                best = key
    return None if best is None else best[2]


def is_message(text: str, synonyms: Mapping[str, Sequence[str]],
               min_words: int) -> bool:
    """
    Whether a QR text reads as a mission message, not a stray code.

    A message names a scene or has at least min_words words. Stray codes
    seen in practice arenas ("J", "I", "27199") are neither.
    """
    if scene_in_message(text, synonyms):
        return True
    return len(re.findall(r'[A-Za-z]+', text)) >= min_words
