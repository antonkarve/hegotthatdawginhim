"""
Bag ground truth (truth.yaml) for the bag-replay gate tests (spec 15).

ROS-free. The owner annotates a walk in two CSV files (items and stops, see
docs/perception/truth/<bag>/README.md); csv_to_truth() turns them into the
truth.yaml data, and parse_truth() validates that data against the
competition vocabulary. consistency() lists soft problems (positions outside
their cell) for the owner to check, without rejecting the file.

The arena block replaces the bag's recorded map -> arena on replay: the
stand-in arena_frame.py can latch a pose from before the robot settled on
the start cell, so the arena is re-derived from the start stop with
arena_from_poses().
"""

import math
from dataclasses import dataclass, field
from typing import Any, Dict, Iterable, List, Optional, Sequence, Tuple

import numpy as np
import yaml

from lite3_perception.core.competition import Vocab
from lite3_perception.core.projection import floor_frame, rpy_matrix

Cell = Tuple[int, int]

CAMERAS = ('left', 'front', 'right')
WALLS = ('+x', '-x', '+y', '-y')
STOP_KINDS = ('start', 'overlay', 'survivor', 'people', 'qr', 'scene_pass',
              'stairs', 'terrain', 'curtain', 'walk')
FEATURE_KINDS = ('stairs', 'terrain', 'curtain')
MISSION_STATES = ('ON_STAIRS', 'ON_TERRAIN', 'PUSHING_CURTAIN')
TASK_FIELDS = ('cell', 'scene', 'label', 'message')
CENTRE_BLOCKED = (True, False, 'partial')
ITEM_LISTS = ('prints', 'qr_codes', 'obstacles', 'features', 'person_areas',
              'scene_items')

TOP_REQUIRED = {'bag', 'layout', 'cells', 'stops'}
TOP_OPTIONAL = {'start_pose_note', 'arena', 'pose_valid_s', 'notes',
                'tasks'} | set(ITEM_LISTS)


class TruthError(ValueError):
    """truth.yaml (or its CSV source) is malformed or inconsistent."""


@dataclass(frozen=True)
class Seen:
    """One item in view at a stop."""

    id: str
    camera: str
    distance_m: Optional[float] = None


@dataclass(frozen=True)
class Stop:
    """One annotated stop or crossing; t in bag seconds."""

    t: Tuple[float, float]
    kinds: Tuple[str, ...]
    cell: Cell
    xy: Optional[Tuple[float, float]]
    cameras: Tuple[str, ...]
    in_view: Tuple[Seen, ...]
    size_cm: Optional[float] = None
    offset_m: Optional[float] = None
    note: str = ''
    mission_state: str = ''       # injected on replay: ON_STAIRS, ...


@dataclass(frozen=True)
class Truth:
    """Validated truth.yaml."""

    bag: str
    layout: str
    cells: Dict[Cell, Dict[str, Any]]
    items: Dict[str, Dict[str, Any]]      # id -> item, with its 'list' name
    stops: Tuple[Stop, ...]
    arena: Optional[np.ndarray] = None    # map -> arena, 4 x 4
    pose_valid_s: Optional[Tuple[float, Optional[float]]] = None
    tasks: Dict[str, Dict[str, Any]] = field(default_factory=dict)

    def stops_of(self, kind: str) -> List[Stop]:
        """Return the stops tagged with kind, in time order."""
        return [s for s in self.stops if kind in s.kinds]

    def pose_valid(self, t: float) -> bool:
        """Whether the bag's SLAM pose can be trusted at bag time t."""
        if self.pose_valid_s is None:
            return True
        start, end = self.pose_valid_s
        return t >= start and (end is None or t <= end)


# CSV conversion ----------------------------------------------------------

def _blank(value: Optional[str]) -> bool:
    return value is None or str(value).strip() == ''


def _num(row: Dict[str, Any], key: str, where: str) -> Optional[float]:
    value = row.get(key)
    if _blank(value):
        return None
    try:
        return float(value)
    except ValueError as e:
        raise TruthError(f'{where}: {key} is not a number: {value!r}') from e


def _cell(row: Dict[str, Any], where: str) -> List[int]:
    out = []
    for key in ('cell_i', 'cell_j'):
        value = _num(row, key, where)
        if value is None or value != int(value):
            raise TruthError(f'{where}: {key} must be an integer')
        out.append(int(value))
    return out


def _xy(row: Dict[str, Any], where: str) -> Optional[List[float]]:
    x, y = _num(row, 'x_m', where), _num(row, 'y_m', where)
    if (x is None) != (y is None):
        raise TruthError(f'{where}: give both x_m and y_m, or neither')
    return None if x is None else [x, y]


def _text(row: Dict[str, Any], key: str) -> Optional[str]:
    value = row.get(key)
    return None if _blank(value) else str(value).strip()


def _split(value: Optional[str]) -> List[str]:
    if _blank(value):
        return []
    return [part.strip() for part in str(value).split(';') if part.strip()]


def _blocked(value: Optional[str], where: str) -> Optional[Any]:
    if _blank(value):
        return None
    text = str(value).strip().lower()
    table = {'yes': True, 'true': True, 'no': False, 'false': False,
             'partial': 'partial'}
    if text not in table:
        raise TruthError(f'{where}: centre_blocked must be yes, no or '
                         f'partial, not {value!r}')
    return table[text]


def _in_view(value: Optional[str], where: str) -> List[Dict[str, Any]]:
    """Parse 'p7@front:0.5; p8@left' into [{id, camera, distance_m}]."""
    out = []
    for part in _split(value):
        name, _, rest = part.partition('@')
        camera, _, dist = rest.partition(':')
        if not name or not camera:
            raise TruthError(f'{where}: in_view entry {part!r} is not '
                             f'id@camera[:distance_m]')
        try:
            distance = float(dist) if dist.strip() else None
        except ValueError as e:
            raise TruthError(f'{where}: bad distance in {part!r}') from e
        out.append({'id': name.strip(), 'camera': camera.strip(),
                    'distance_m': distance})
    return out


def shift_rows(rows: Iterable[Dict[str, Any]], origin_cell: Sequence[int],
               pitch: float) -> List[Dict[str, Any]]:
    """
    Move CSV rows from the annotator's map grid into arena cells.

    origin_cell is the annotator's index of the arena origin (the start
    cell). It is subtracted from cell_i and cell_j, and origin_cell * pitch
    from x_m and y_m. The axes must already agree with arena (+x the start
    heading, +y to its left). Blank fields stay blank; other fields are
    copied unchanged, so a bad value still fails in csv_to_truth().
    """
    out = []
    for row in rows:
        row = dict(row)
        for key, xy_key, off in (('cell_i', 'x_m', origin_cell[0]),
                                 ('cell_j', 'y_m', origin_cell[1])):
            for name, step in ((key, 1.0), (xy_key, pitch)):
                value = row.get(name)
                if _blank(value):
                    continue
                try:
                    number = float(value)
                except ValueError:
                    continue
                shifted = number - off * step
                row[name] = (str(int(shifted)) if name == key
                             and shifted == int(shifted)
                             else f'{round(shifted, 3):g}')
        out.append(row)
    return out


def tasks_from_csv(rows: Iterable[Dict[str, Any]]) -> Dict[str, Any]:
    """
    Read the expected answers from tasks.csv rows.

    Columns task_id, cell_i, cell_j, scene, label, message; a blank field
    is not checked. A task without a row has no answer in this layout.
    """
    out: Dict[str, Any] = {}
    for n, row in enumerate(rows, start=2):
        where = f'tasks.csv line {n}'
        task_id = _text(row, 'task_id')
        if task_id is None:
            continue
        answer: Dict[str, Any] = {}
        if not (_blank(row.get('cell_i')) and _blank(row.get('cell_j'))):
            answer['cell'] = _cell(row, where)
        for key in ('scene', 'label', 'message'):
            value = _text(row, key)
            if value is not None:
                answer[key] = value
        out[task_id] = answer
    return out


def csv_to_truth(items: Iterable[Dict[str, Any]],
                 stops: Iterable[Dict[str, Any]], bag: str,
                 layout: str) -> Dict[str, Any]:
    """
    Build truth.yaml data from the rows of items.csv and stops.csv.

    Rows are dicts as csv.DictReader gives them. Kind 'survivor' is taken
    as 'print'. centre_blocked is a cell property: the value of any row in
    the cell, which must agree. Rows whose id or notes contain EXAMPLE are
    template examples and are dropped.
    """
    cells: Dict[Tuple[int, int], Dict[str, Any]] = {}
    lists: Dict[str, List[Dict[str, Any]]] = {k: [] for k in ITEM_LISTS}

    def cell_entry(cell: List[int]) -> Dict[str, Any]:
        return cells.setdefault(tuple(cell), {
            'cell': list(cell), 'scene': 'none', 'objects': [],
            'hazards': [], 'survivors': 0, 'qr': [], 'centre_blocked': None})

    for n, row in enumerate(items, start=2):
        where = f'items.csv line {n}'
        item_id = _text(row, 'id')
        if item_id is None or 'EXAMPLE' in item_id \
                or 'EXAMPLE' in (_text(row, 'notes') or ''):
            continue
        kind = (_text(row, 'kind') or '').lower()
        cell = _cell(row, where)
        xy = _xy(row, where)
        note = _text(row, 'notes') or ''
        label = _text(row, 'label_or_text')
        blocked = _blocked(row.get('centre_blocked'), where)
        located = kind not in ('person_area', 'obstacle') + FEATURE_KINDS
        if located or blocked is not None:
            entry = cell_entry(cell)
            if blocked is not None:
                if entry['centre_blocked'] not in (None, blocked):
                    raise TruthError(f'{where}: centre_blocked {blocked} '
                                     f'disagrees with another row in cell '
                                     f'{cell}')
                entry['centre_blocked'] = blocked
        item: Dict[str, Any] = {'id': item_id, 'cell': cell}
        if xy is not None:
            item['xy'] = xy
        if kind in ('print', 'survivor'):
            item.update(wall=_text(row, 'wall'),
                        height_m=_num(row, 'height_m', where))
            cells[tuple(cell)]['survivors'] += 1
            lists['prints'].append(item)
        elif kind == 'qr':
            if label is None:
                raise TruthError(f'{where}: a qr row needs its text in '
                                 f'label_or_text')
            item.update(wall=_text(row, 'wall'),
                        height_m=_num(row, 'height_m', where),
                        size_cm=_num(row, 'size_cm', where), text=label)
            cells[tuple(cell)]['qr'].append(label)
            lists['qr_codes'].append(item)
        elif kind == 'scene':
            scene = _text(row, 'scene') or label
            if scene is None:
                raise TruthError(f'{where}: a scene row needs its scene')
            cells[tuple(cell)]['scene'] = scene
            cells[tuple(cell)]['id'] = item_id
            item = {}
        elif kind in ('object', 'hazard'):
            if label is None:
                raise TruthError(f'{where}: an {kind} row needs its label')
            cells[tuple(cell)][kind + 's'].append(label)
            item.update(kind=kind, label=label)
            height = _num(row, 'height_m', where)
            if height is not None:
                item['height_m'] = height
            if _text(row, 'wall'):
                item['wall'] = _text(row, 'wall')
            lists['scene_items'].append(item)
        elif kind == 'obstacle':
            item['label'] = label or note
            lists['obstacles'].append(item)
        elif kind in FEATURE_KINDS:
            item['kind'] = kind
            if _text(row, 'wall'):
                item['wall'] = _text(row, 'wall')   # a curtain's side
            lists['features'].append(item)
        elif kind == 'person_area':
            lists['person_areas'].append(item)
        else:
            raise TruthError(f'{where}: unknown kind {kind!r}')
        if item and note and note != item.get('label'):
            item['note'] = note

    stop_list = []
    for n, row in enumerate(stops, start=2):
        where = f'stops.csv line {n}'
        note = _text(row, 'notes') or ''
        if 'EXAMPLE' in note:
            continue
        t0, t1 = _num(row, 't_start_s', where), _num(row, 't_end_s', where)
        if t0 is None or t1 is None:
            raise TruthError(f'{where}: t_start_s and t_end_s are required')
        stop: Dict[str, Any] = {
            't': [t0, t1],
            'kinds': [k.lower() for k in _split(row.get('kind'))],
            'cell': _cell(row, where),
            'xy': _xy(row, where),
            'cameras': _split(row.get('cameras')),
            'in_view': _in_view(row.get('in_view'), where),
        }
        for key in ('size_cm', 'offset_m'):
            value = _num(row, key, where)
            if value is not None:
                stop[key] = value
        state = _text(row, 'mission_state')
        if state:
            stop['mission_state'] = state.upper()
        if note:
            stop['note'] = note
        stop_list.append(stop)

    for entry in cells.values():
        if entry['centre_blocked'] is None:
            entry['centre_blocked'] = False
    out: Dict[str, Any] = {'bag': bag, 'layout': layout,
                           'cells': sorted(cells.values(),
                                           key=lambda c: c['cell'])}
    for key in ITEM_LISTS:
        out[key] = lists[key]
    out['stops'] = stop_list
    return out


# Arena -------------------------------------------------------------------

def arena_from_poses(poses: Sequence[np.ndarray],
                     base_height_m: float) -> np.ndarray:
    """
    Derive map -> arena from map -> base_link poses still on the start.

    The median position and the circular mean heading, so a few poses from
    the robot settling do not move the origin; z on the floor (floor_frame).
    """
    if not poses:
        raise TruthError('no poses to derive the arena from')
    stack = np.asarray(poses, dtype=float)
    yaws = np.arctan2(stack[:, 1, 0], stack[:, 0, 0])
    yaw = math.atan2(float(np.mean(np.sin(yaws))),
                     float(np.mean(np.cos(yaws))))
    t = np.eye(4)
    t[:3, :3] = rpy_matrix(0.0, 0.0, yaw)
    t[:3, 3] = np.median(stack[:, :3, 3], axis=0)
    return floor_frame(t, base_height_m)


def arena_block(t: np.ndarray, source: str) -> Dict[str, Any]:
    """Return the truth.yaml 'arena' entry for a map -> arena transform."""
    yaw = math.degrees(math.atan2(t[1, 0], t[0, 0]))
    return {'xyz': [round(float(v), 4) for v in t[:3, 3]],
            'yaw_deg': round(yaw, 3), 'source': source}


def _parse_arena(data: Any) -> np.ndarray:
    _keys(data, {'xyz', 'yaw_deg'}, {'source'}, 'arena')
    xyz = data['xyz']
    if not isinstance(xyz, list) or len(xyz) != 3:
        raise TruthError('arena.xyz must be [x, y, z]')
    t = np.eye(4)
    t[:3, :3] = rpy_matrix(0.0, 0.0, math.radians(float(data['yaw_deg'])))
    t[:3, 3] = [float(v) for v in xyz]
    return t


# Validation --------------------------------------------------------------

def load_truth(path: str, vocab: Vocab,
               task_ids: Sequence[str] = ()) -> Truth:
    """Read and validate a truth.yaml file."""
    try:
        with open(path, encoding='utf-8') as f:
            data = yaml.safe_load(f)
    except OSError as e:
        raise TruthError(f'cannot read {path}: {e}') from e
    except yaml.YAMLError as e:
        raise TruthError(f'invalid YAML in {path}: {e}') from e
    return parse_truth(data, vocab, task_ids)


def _keys(data: Any, required: set, optional: set, where: str) -> None:
    if not isinstance(data, dict):
        raise TruthError(f'{where} must be a mapping')
    missing = required - set(data)
    extra = set(data) - required - optional
    if missing:
        raise TruthError(f'{where}: missing {sorted(missing)}')
    if extra:
        raise TruthError(f'{where}: unknown keys {sorted(extra)}')


def _as_cell(value: Any, where: str) -> Cell:
    if (not isinstance(value, (list, tuple)) or len(value) != 2
            or not all(isinstance(v, int) for v in value)):
        raise TruthError(f'{where}: cell must be [i, j] integers')
    return (value[0], value[1])


def _as_xy(value: Any, where: str) -> Optional[Tuple[float, float]]:
    if value is None:
        return None
    if (not isinstance(value, (list, tuple)) or len(value) != 2
            or not all(isinstance(v, (int, float)) for v in value)):
        raise TruthError(f'{where}: xy must be [x, y]')
    return (float(value[0]), float(value[1]))


def _member(value: Any, allowed: Sequence[Any], where: str) -> None:
    if value not in allowed:
        raise TruthError(f'{where}: {value!r} is not one of {list(allowed)}')


def parse_truth(data: Any, vocab: Vocab,
                task_ids: Sequence[str] = ()) -> Truth:
    """Validate parsed truth.yaml data; task_ids: tasks in competition.yaml."""
    _keys(data, TOP_REQUIRED, TOP_OPTIONAL, 'truth')

    cells: Dict[Cell, Dict[str, Any]] = {}
    for n, entry in enumerate(data['cells'] or []):
        where = f'cells[{n}]'
        _keys(entry, {'cell'}, {'id', 'scene', 'objects', 'hazards',
                                'survivors', 'qr', 'centre_blocked'}, where)
        cell = _as_cell(entry['cell'], where)
        if cell in cells:
            raise TruthError(f'{where}: cell {list(cell)} listed twice')
        _member(entry.get('scene', 'none'),
                ('none',) + tuple(vocab.scene_types), f'{where}.scene')
        for label in entry.get('objects') or []:
            _member(label, vocab.object_labels, f'{where}.objects')
        for label in entry.get('hazards') or []:
            _member(label, vocab.hazard_labels, f'{where}.hazards')
        _member(entry.get('centre_blocked', False), CENTRE_BLOCKED,
                f'{where}.centre_blocked')
        qr = entry.get('qr') or []
        if not isinstance(qr, list) or not all(isinstance(q, str)
                                               for q in qr):
            raise TruthError(f'{where}.qr must be a list of texts')
        cells[cell] = entry

    items: Dict[str, Dict[str, Any]] = {}
    for scene_cell in cells.values():
        if 'id' in scene_cell:
            items[scene_cell['id']] = dict(scene_cell, list='cells')
    optional = {
        'prints': {'xy', 'wall', 'height_m', 'note'},
        'qr_codes': {'xy', 'wall', 'height_m', 'size_cm', 'text', 'note'},
        'obstacles': {'xy', 'label', 'note'},
        'features': {'xy', 'kind', 'wall', 'note'},
        'person_areas': {'xy', 'note'},
        'scene_items': {'xy', 'kind', 'label', 'wall', 'height_m', 'note'},
    }
    for name in ITEM_LISTS:
        for n, item in enumerate(data.get(name) or []):
            where = f'{name}[{n}]'
            _keys(item, {'id', 'cell'}, optional[name], where)
            cell = _as_cell(item['cell'], where)
            _as_xy(item.get('xy'), where)
            if item.get('wall') is not None:
                _member(item['wall'], WALLS, f'{where}.wall')
            if name == 'features':
                _member(item.get('kind'), FEATURE_KINDS, f'{where}.kind')
            if name == 'scene_items':
                _member(item.get('kind'), ('object', 'hazard'),
                        f'{where}.kind')
                _member(item.get('label'),
                        vocab.object_labels if item['kind'] == 'object'
                        else vocab.hazard_labels, f'{where}.label')
            if name == 'qr_codes' and not isinstance(item.get('text'), str):
                raise TruthError(f'{where}: text is required')
            if name in ('prints', 'qr_codes') and cell not in cells:
                raise TruthError(f'{where}: cell {list(cell)} is not in '
                                 f'cells')
            if item['id'] in items:
                raise TruthError(f'{where}: id {item["id"]!r} used twice')
            items[item['id']] = dict(item, list=name)

    stops = []
    for n, entry in enumerate(data['stops'] or []):
        where = f'stops[{n}]'
        _keys(entry, {'t', 'kinds', 'cell'},
              {'xy', 'cameras', 'in_view', 'size_cm', 'offset_m', 'note',
               'mission_state'}, where)
        if entry.get('mission_state'):
            _member(entry['mission_state'], MISSION_STATES,
                    f'{where}.mission_state')
        t = entry['t']
        if (not isinstance(t, list) or len(t) != 2
                or not all(isinstance(v, (int, float)) for v in t)
                or t[0] > t[1] or t[0] < 0):
            raise TruthError(f'{where}.t must be [start, end] bag seconds, '
                             f'start <= end')
        if stops and t[0] < stops[-1].t[0]:
            raise TruthError(f'{where}: stops must be in time order')
        if not entry['kinds']:
            raise TruthError(f'{where}: kinds is empty')
        for kind in entry['kinds']:
            _member(kind, STOP_KINDS, f'{where}.kinds')
        cameras = entry.get('cameras') or []
        for camera in cameras:
            _member(camera, CAMERAS, f'{where}.cameras')
        seen = []
        for m, view in enumerate(entry.get('in_view') or []):
            w = f'{where}.in_view[{m}]'
            _keys(view, {'id', 'camera'}, {'distance_m'}, w)
            if view['id'] not in items:
                raise TruthError(f'{w}: unknown item {view["id"]!r}')
            _member(view['camera'], CAMERAS, f'{w}.camera')
            seen.append(Seen(view['id'], view['camera'],
                             view.get('distance_m')))
        stops.append(Stop(
            t=(float(t[0]), float(t[1])), kinds=tuple(entry['kinds']),
            cell=_as_cell(entry['cell'], where),
            xy=_as_xy(entry.get('xy'), where), cameras=tuple(cameras),
            in_view=tuple(seen), size_cm=entry.get('size_cm'),
            offset_m=entry.get('offset_m'), note=entry.get('note', ''),
            mission_state=entry.get('mission_state', '')))

    valid = data.get('pose_valid_s')
    if valid is not None:
        if (not isinstance(valid, list) or len(valid) != 2
                or not isinstance(valid[0], (int, float))
                or not (valid[1] is None
                        or isinstance(valid[1], (int, float)))):
            raise TruthError('pose_valid_s must be [start, end or null]')
        valid = (float(valid[0]),
                 None if valid[1] is None else float(valid[1]))

    tasks = data.get('tasks') or {}
    if not isinstance(tasks, dict):
        raise TruthError('tasks must be a mapping')
    for task_id, answer in tasks.items():
        if task_ids and task_id not in task_ids:
            raise TruthError(f'tasks: {task_id} is not in competition.yaml')
        _keys(answer, set(), set(TASK_FIELDS), f'tasks.{task_id}')
        if 'cell' in answer:
            answer['cell'] = _as_cell(answer['cell'], f'tasks.{task_id}')
        if answer.get('scene') is not None:
            _member(answer['scene'], tuple(vocab.scene_types),
                    f'tasks.{task_id}.scene')

    return Truth(
        bag=str(data['bag']), layout=str(data['layout']), cells=cells,
        items=items, stops=tuple(stops),
        arena=_parse_arena(data['arena']) if data.get('arena') else None,
        pose_valid_s=valid, tasks=tasks)


def consistency(truth: Truth, pitch: float) -> List[str]:
    """
    Soft problems for the owner to check; an empty list is clean.

    A position more than half a pitch (plus 5 cm) from its cell's centre is
    in another cell; items on a wall may be up to 0.6 pitch out.
    """
    out = []

    def check(xy, cell, limit, what):
        if xy is None:
            return
        dx = abs(xy[0] - cell[0] * pitch)
        dy = abs(xy[1] - cell[1] * pitch)
        if max(dx, dy) > limit:
            out.append(f'{what}: xy {list(xy)} is outside cell {list(cell)}')

    for item_id, item in truth.items.items():
        if item['list'] in ('prints', 'qr_codes', 'obstacles', 'features'):
            check(item.get('xy'), item['cell'], 0.6 * pitch + 0.05,
                  item_id)
    for stop in truth.stops:
        check(stop.xy, stop.cell, 0.5 * pitch + 0.05,
              f'stop at {stop.t[0]:g} s')
        for seen in stop.in_view:
            if stop.cameras and seen.camera not in stop.cameras:
                out.append(f'stop at {stop.t[0]:g} s: {seen.id} is seen by '
                           f'{seen.camera}, which is not in its cameras')
    for kind in ('survivor', 'qr'):
        wanted = 'prints' if kind == 'survivor' else 'qr_codes'
        for stop in truth.stops_of(kind):
            if not any(truth.items[s.id]['list'] == wanted
                       for s in stop.in_view):
                out.append(f'stop at {stop.t[0]:g} s is tagged {kind} but '
                           f'has no {wanted[:-1]} in view')
    return out
