"""
Scene evidence as boxes, placed by lidar (experiment, 2026-11-24).

ROS-free. The cloud VLM is asked for a box around every item that shows
what an area is set up as (objects, scene props, hazard signs, printed
people), each with the scene type it suggests. lidar_fusion places each
box like a detector box; the item then counts for the cell it is in, not
for the cell the robot stands in. tools/scene_boxes.py runs the
experiment and compares it with the per-cell prompt (10.3).
"""

import json
import math
from collections import Counter, defaultdict
from dataclasses import dataclass, field
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

from lite3_perception.core.cells import snap
from lite3_perception.core.labels import from_box_2d

Cell = Tuple[int, int]
PREFIX = 'vlm'
PERSON = 'printed_person'
PROP = 'scene_prop'
NONE = 'none'

BOX_PROMPT = """\
The image is from one camera of a robot in a robotics competition arena:
a grid of cells about 1 m x 1 m with low walls. The arena is a simulated
post-disaster environment. Some cells are set up as rooms ({scene_types})
with miniature, toy, cardboard or printed props; interpret props as the
real-world objects or places they represent.

Find every item inside the arena that shows what kind of room an area is
set up as, every hazard warning sign, and every printed picture of a
person. Ignore anything outside the arena walls (real people, furniture,
equipment, the room beyond).

Return one JSON object {{"items": [...]}}. Each item has:
- "label": one of {object_labels} for those objects; one of
  {hazard_labels} for a hazard sign (yellow triangle with a black
  pictogram: high_voltage a lightning bolt, radioactive a trefoil,
  chemical a corrosive symbol or a flask, biological the biohazard
  symbol, flammable a flame); "printed_person" for a printed picture of
  a person; "scene_prop" for any other prop that suggests a room type
  (furniture, appliances, signs, tools, equipment).
- "scene_type": the room type this item suggests: one of {scene_types},
  or "none" if it suggests none.
- "box_2d": [ymin, xmin, ymax, xmax], integers 0-1000 relative to the
  image height (y) and width (x), tight around the item.

Use [] if there is nothing. Do not invent items you cannot see. Output
valid JSON only."""


def build_box_prompt(scene_types: Sequence[str], object_labels: Sequence[str],
                     hazard_labels: Sequence[str]) -> str:
    """Fill the vocabularies into BOX_PROMPT."""
    return BOX_PROMPT.format(scene_types=', '.join(scene_types),
                             object_labels=', '.join(object_labels),
                             hazard_labels=', '.join(hazard_labels))


def box_labels(object_labels: Sequence[str],
               hazard_labels: Sequence[str]) -> List[str]:
    """Every label a box may carry."""
    return list(object_labels) + list(hazard_labels) + [PERSON, PROP]


def box_schema(scene_types: Sequence[str], object_labels: Sequence[str],
               hazard_labels: Sequence[str]) -> dict:
    """JSON schema for the reply (Gemini responseJsonSchema)."""
    labels = box_labels(object_labels, hazard_labels)
    return {
        'type': 'object',
        'properties': {'items': {'type': 'array', 'items': {
            'type': 'object',
            'properties': {
                'label': {'type': 'string', 'enum': labels},
                'scene_type': {'type': 'string',
                               'enum': list(scene_types) + [NONE]},
                'box_2d': {'type': 'array', 'items': {'type': 'integer'},
                           'minItems': 4, 'maxItems': 4},
            },
            'required': ['label', 'scene_type', 'box_2d'],
        }}},
        'required': ['items'],
    }


@dataclass(frozen=True)
class Item:
    """One box from the VLM, in pixels (centre and size)."""

    label: str
    scene_type: str
    cx: float
    cy: float
    w: float
    h: float


def parse_items(text: str, width: int, height: int,
                allowed_labels: Iterable[str],
                allowed_scenes: Iterable[str]) -> List[Item]:
    """Parse a reply into pixel boxes; unknown values and bad boxes dropped."""
    try:
        data = json.loads(text)
    except (TypeError, ValueError):
        return []
    labels, scenes = set(allowed_labels), set(allowed_scenes) | {NONE}
    out = []
    for it in data.get('items', []) if isinstance(data, dict) else []:
        if not isinstance(it, dict) or it.get('label') not in labels:
            continue
        scene = it.get('scene_type', NONE)
        scene = scene if scene in scenes else NONE
        lab = from_box_2d(it['label'], it.get('box_2d', []))
        if lab is None:
            continue
        out.append(Item(it['label'], scene, lab.cx * width,
                        lab.cy * height, lab.w * width, lab.h * height))
    return out


def class_name(item: Item) -> str:
    """Return the detection class carrying label and scene."""
    return f'{PREFIX}:{item.label}:{item.scene_type}'


def split_class(name: str) -> Optional[Tuple[str, str]]:
    """(label, scene) from class_name(), or None for other classes."""
    parts = name.split(':')
    if len(parts) != 3 or parts[0] != PREFIX:
        return None
    return parts[1], parts[2]


def vote_labels(label: str) -> List[str]:
    """Labels a box adds to its cell: survivor for a printed person."""
    if label == PERSON:
        return ['survivor']
    return [] if label == PROP else [label]


def away_cell(point: Sequence[float], camera: Sequence[float], pitch: float,
              depth_bias_m: float) -> Cell:
    """
    Cell of a scene item: moved depth_bias_m away from the camera, snapped.

    The nearest lidar cluster in a prop's box is its near face or the wall
    in front of it, often on the near boundary of the prop's cell (as for
    the stairs, spec 8.3).
    """
    dx, dy = point[0] - camera[0], point[1] - camera[1]
    d = math.hypot(dx, dy)
    k = depth_bias_m / d if d > 0 else 0.0
    return snap((point[0] + k * dx, point[1] + k * dy), pitch)


@dataclass
class CellEvidence:
    """What one method found for one cell, counted once per frame."""

    scenes: Counter = field(default_factory=Counter)
    labels: Counter = field(default_factory=Counter)
    views: Dict[str, list] = field(default_factory=lambda: defaultdict(list))

    def leading(self, min_frames: int = 1, min_views: int = 1,
                view_sep_m: float = 0.0) -> str:
        """
        Top scene other than none with at least min_frames, else ''.

        With min_views > 1, only scenes seen from at least min_views
        camera positions view_sep_m apart take part.
        """
        top = [(n, s) for s, n in self.scenes.items() if s != NONE and (
            min_views <= 1
            or distinct_views(self.views.get(s, []), view_sep_m)
            >= min_views)]
        if not top:
            return ''
        n, s = max(top)
        tied = [x for m, x in top if m == n]
        return s if n >= min_frames and len(tied) == 1 else ''


def distinct_views(points: Sequence[Sequence[float]], sep_m: float) -> int:
    """Count points greedily kept at least sep_m from every kept point."""
    kept: list = []
    for p in points:
        if all(math.hypot(p[0] - q[0], p[1] - q[1]) >= sep_m for q in kept):
            kept.append(p)
    return len(kept)


def accumulate(frames: Iterable[tuple]) -> Dict[Cell, CellEvidence]:
    """
    Evidence per cell from (frame key, cell, scene, labels[, camera xy]).

    A frame counts each scene and label at most once per cell, so one
    picture with three kitchen props is one kitchen vote for that cell.
    The optional camera position is kept per scene for leading().
    """
    seen = set()
    out: Dict[Cell, CellEvidence] = defaultdict(CellEvidence)
    for key, cell, scene, labels, *pos in frames:
        ev = out[cell]
        if scene and (key, cell, 's', scene) not in seen:
            seen.add((key, cell, 's', scene))
            ev.scenes[scene] += 1
            if pos:
                ev.views[scene].append(tuple(pos[0][:2]))
        for lab in labels:
            if (key, cell, 'l', lab) not in seen:
                seen.add((key, cell, 'l', lab))
                ev.labels[lab] += 1
    return dict(out)


UNIQUE_MODES = ('off', 'lead', 'greedy')


def resolve(evidence: Dict[Cell, CellEvidence], min_frames: int = 1,
            min_views: int = 1, view_sep_m: float = 0.0,
            unique: str = 'off',
            keep: Optional[Dict[Cell, str]] = None) -> Dict[Cell, str]:
    """
    Scene per cell, with each scene type used at most once if unique.

    off: each cell's leading scene. lead: a cell keeps its leading scene
    only if no other cell has more votes for it (ties drop all). greedy:
    (votes, cell, scene) taken in falling vote order, each cell and each
    scene used once, so a cell beaten on its first scene can take its next.
    A tie for a scene drops it, unless one of the tied cells holds it in
    keep (the previous assignment): that cell keeps it.
    """
    if unique not in UNIQUE_MODES:
        raise ValueError(f'unique must be one of {UNIQUE_MODES}')
    keep = keep or {}
    if unique == 'greedy':
        cand = sorted(
            ((n, c, s) for c, ev in evidence.items()
             for s, n in ev.scenes.items()
             if s != NONE and n >= min_frames and (
                 min_views <= 1 or distinct_views(
                     ev.views.get(s, []), view_sep_m) >= min_views)),
            key=lambda x: (-x[0], keep.get(x[1]) != x[2]))
        out: Dict[Cell, str] = {}
        used = set()
        for i, (n, c, s) in enumerate(cand):
            if c in out or s in used:
                continue
            rivals = [x for x in cand[i + 1:] if x[0] == n and x[2] == s
                      and x[1] not in out]
            if rivals and keep.get(c) != s:
                used.add(s)
                continue
            out[c] = s
            used.add(s)
        return out
    leads = {c: ev.leading(min_frames, min_views, view_sep_m)
             for c, ev in evidence.items()}
    leads = {c: s for c, s in leads.items() if s}
    if unique == 'off':
        return leads
    out = {}
    for c, s in leads.items():
        n = evidence[c].scenes[s]
        if all(evidence[d].scenes[s] < n for d in leads if d != c):
            out[c] = s
    return out
