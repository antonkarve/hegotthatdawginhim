"""
Course VLM benchmark analysis (tools/course_vlm_bench.py).

ROS-free. Builds the box prompt in each coordinate format under test,
checks a box reply's form (JSON, item fields, the coordinate range the
model actually used) and converts its boxes to pixel Items with
core/scene_boxes.parse_items, and summarises latencies.

Formats:
- box2d: the production prompt (core/scene_boxes.BOX_PROMPT), "box_2d" =
  [ymin, xmin, ymax, xmax] in 0-1000. Gemini's native convention; whether
  the course server's model follows it is what the benchmark measures.
- xyxy_px: the same prompt asking for "box" = [x_min, y_min, x_max, y_max]
  in pixels of the image as sent, a convention many other models use.
"""

import json
import statistics
import time
from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional, Sequence

from lite3_perception.core import scene_boxes as sb
from lite3_perception.core.validation import unwrap_fence

BOX_FORMATS = ('box2d', 'xyxy_px')
SCALE = 1000.0

BOX2D_FIELD = '''- "box_2d": [ymin, xmin, ymax, xmax], integers 0-1000 relative to the
  image height (y) and width (x), tight around the item.'''
XYXY_FIELD = '''- "box": [x_min, y_min, x_max, y_max], integer pixel coordinates in
  this {width} x {height} image (origin at the top left), tight around the
  item.'''


def box_prompt(fmt: str, scene_types: Sequence[str],
               object_labels: Sequence[str], hazard_labels: Sequence[str],
               width: int, height: int) -> str:
    """Box prompt for one format; width x height is the image as sent."""
    base = sb.build_box_prompt(scene_types, object_labels, hazard_labels)
    if fmt == 'box2d':
        return base
    if fmt == 'xyxy_px':
        if BOX2D_FIELD not in base:
            raise ValueError('BOX_PROMPT no longer carries the box_2d field')
        return base.replace(BOX2D_FIELD, XYXY_FIELD.format(
            width=width, height=height))
    raise ValueError(f'unknown box format {fmt!r}')


def coord_style(values: Sequence[float], sent_w: int, sent_h: int) -> str:
    """
    Name the coordinate range a reply's numbers fall in.

    'unit' (all <= 1, fractions), 'thousand' (<= 1000), 'pixels' (<= the
    sent image's larger side, above 1000 only when that side is), 'beyond'
    (larger than any of these), or 'none' without numbers.
    """
    if not values:
        return 'none'
    top = max(abs(v) for v in values)
    if top <= 1.0:
        return 'unit'
    if top <= SCALE:
        return 'thousand'
    if top <= max(sent_w, sent_h):
        return 'pixels'
    return 'beyond'


@dataclass
class BoxReport:
    """One box reply checked for form."""

    json_ok: bool = False
    fenced: bool = False
    n_items: int = 0                  # entries in "items"
    n_wellformed: int = 0             # label, scene_type and 4 numbers
    n_label_ok: int = 0               # well-formed with a known label
    n_in_range: int = 0               # well-formed and inside the format's range
    style: str = 'none'               # coord_style of all box numbers
    items: List[sb.Item] = field(default_factory=list)   # pixel boxes
    box2d_items: List[dict] = field(default_factory=list)  # as box_2d 0-1000
    error: str = ''


def _numbers(box) -> Optional[List[float]]:
    if not isinstance(box, (list, tuple)) or len(box) != 4:
        return None
    if any(isinstance(v, bool) or not isinstance(v, (int, float))
           for v in box):
        return None
    return [float(v) for v in box]


def analyse_box_reply(text: str, fmt: str, sent_w: int, sent_h: int,
                      frame_w: int, frame_h: int,
                      labels: Sequence[str],
                      scenes: Sequence[str]) -> BoxReport:
    """
    Check one box reply and convert its boxes to pixels of the frame.

    sent_w x sent_h is the image the server saw; frame_w x frame_h the
    frame the pixel Items refer to (the same picture, maybe larger).
    """
    rep = BoxReport()
    body, rep.fenced = unwrap_fence(text or '')
    try:
        data = json.loads(body)
    except ValueError as e:
        rep.error = f'not JSON: {e}'
        return rep
    raw = data.get('items') if isinstance(data, dict) else None
    if not isinstance(raw, list):
        rep.error = 'no "items" list'
        return rep
    rep.json_ok = True
    rep.n_items = len(raw)
    key = 'box_2d' if fmt == 'box2d' else 'box'
    known = set(labels)
    every, normalised = [], []
    for it in raw:
        if not isinstance(it, dict) or not isinstance(it.get('label'), str) \
                or 'scene_type' not in it:
            continue
        nums = _numbers(it.get(key))
        if nums is None:
            continue
        rep.n_wellformed += 1
        every.extend(nums)
        if it['label'] in known:
            rep.n_label_ok += 1
        if fmt == 'box2d':
            ok = all(0.0 <= v <= SCALE for v in nums)
            box2d = nums
        else:
            x1, y1, x2, y2 = nums
            ok = (all(0.0 <= v <= sent_w for v in (x1, x2))
                  and all(0.0 <= v <= sent_h for v in (y1, y2)))
            box2d = [y1 / sent_h * SCALE, x1 / sent_w * SCALE,
                     y2 / sent_h * SCALE, x2 / sent_w * SCALE]
        if ok:
            rep.n_in_range += 1
        normalised.append({'label': it['label'],
                           'scene_type': it['scene_type'], 'box_2d': box2d})
    rep.style = coord_style(every, sent_w, sent_h)
    rep.box2d_items = normalised
    rep.items = sb.parse_items(json.dumps({'items': normalised}), frame_w,
                               frame_h, labels, scenes)
    return rep


def latency_summary(values: Sequence[float]) -> Dict[str, float]:
    """n, median, p95, min, max and mean of a list of seconds."""
    v = sorted(x for x in values if x is not None)
    if not v:
        return {'n': 0}
    return {'n': len(v), 'median': statistics.median(v),
            'p95': v[min(len(v) - 1, int(0.95 * len(v)))],
            'min': v[0], 'max': v[-1], 'mean': sum(v) / len(v)}


def format_latency(s: Dict[str, float]) -> str:
    """One line from latency_summary()."""
    if not s.get('n'):
        return 'no values'
    return (f'median {s["median"]:.2f} s, p95 {s["p95"]:.2f} s, min '
            f'{s["min"]:.2f} s, max {s["max"]:.2f} s (n {s["n"]})')


class Pacer:
    """
    Keeps request starts at least gap_s apart (course server, 12.5).

    The course server refuses a group's request that starts less than
    about 2 s after its previous one (HTTP 429 group_cooldown; measured
    2026-11-26, the exact interval UNVERIFIED).
    """

    def __init__(self, gap_s: float,
                 clock: Callable[[], float] = time.monotonic,
                 sleep: Callable[[float], None] = time.sleep) -> None:
        """Set the gap; no request sent yet."""
        self.gap_s = gap_s
        self._clock, self.sleep = clock, sleep
        self._last: Optional[float] = None

    def wait(self) -> None:
        """Sleep until a request may start, and mark it started."""
        now = self._clock()
        if self._last is not None and now - self._last < self.gap_s:
            self.sleep(self.gap_s - (now - self._last))
            now = self._clock()
        self._last = now


def is_cooldown(error: str) -> bool:
    """Whether a reply error is the course server's HTTP 429."""
    return error.startswith('HTTP 429')


def query_paced(backend, jpeg: bytes, prompt: str, timeout_s: float,
                pacer: Pacer, cooldown_retries: int = 3):
    """
    Send one query through the pacer; resend after a cooldown refusal.

    Returns (reply, number of 429 refusals). Each resend waits for the
    pacer, or for Retry-After when the server sends one.
    """
    refusals = 0
    while True:
        pacer.wait()
        reply = backend.query(jpeg, prompt, timeout_s)
        if reply.ok or not is_cooldown(reply.error) \
                or refusals >= cooldown_retries:
            return reply, refusals
        refusals += 1
        if reply.retry_after_s:
            pacer.sleep(reply.retry_after_s)
