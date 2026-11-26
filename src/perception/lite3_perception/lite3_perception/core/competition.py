"""
Load and validate competition.yaml (SPEC_PERCEPTION.md sections 11.1 and 14).

ROS-free. Every task target must lie in its vocabulary and every task type
must be supported; anything else raises CompetitionError, so a bad file stops
the reporter at start-up instead of producing invalid submissions in a run.
"""

import re
from dataclasses import dataclass, field
from typing import Any, Dict, Mapping, Optional, Tuple

import yaml

SUPPORTED_TASK_TYPES = ('object', 'hazard', 'survivor', 'qr')
ANY = 'any'
# Booklet v6.4 p. 14: M03 is the survivor beside the QR code, M05 the other.
QR_LINKS = ('with', 'without')
URL_SCHEMES = ('http://', 'https://')
# Organiser notice, 26 Nov: one scoring endpoint per arena, A (left facing
# the canteen) and B (right); in competition either is evaluated.
ARENA_RE = re.compile(r'^[A-Z]$')
# Booklet p. 9: group##_XXXX, a four-character alphanumeric PIN.
GROUP_ID_RE = re.compile(r'^group\d{2}_[A-Za-z0-9]{4}$')

TOP_KEYS = {'group_id', 'scoring', 'vlm', 'vocab', 'scene_synonyms', 'tasks'}
VOCAB_KEYS = {'task_types', 'scene_types', 'object_labels', 'hazard_labels'}
TASK_KEYS = {
    'object': ({'task_type', 'label'}, {'scene_type'}),
    'hazard': ({'task_type', 'label'}, {'scene_type'}),
    'survivor': ({'task_type', 'scene_type', 'qr'}, set()),
    'qr': ({'task_type'}, set()),
}


class CompetitionError(ValueError):
    """competition.yaml is malformed or names a value outside its vocabulary."""


@dataclass(frozen=True)
class Vocab:
    """Fixed vocabularies from the booklet."""

    task_types: Tuple[str, ...]
    scene_types: Tuple[str, ...]
    object_labels: Tuple[str, ...]
    hazard_labels: Tuple[str, ...]


@dataclass(frozen=True)
class CloudVlm:
    """Cloud VLM backend settings. The API key itself is never stored."""

    provider: str
    model: str
    api_key_env: str


@dataclass(frozen=True)
class TaskTarget:
    """One task and its target, as written before the run."""

    task_id: str
    task_type: str
    label: Optional[str] = None
    scene_type: Optional[str] = None
    qr: Optional[str] = None          # survivor tasks: 'with' or 'without'


@dataclass(frozen=True)
class Competition:
    """Validated contents of competition.yaml."""

    group_id: str
    scoring_url: str                  # the endpoint of scoring_arena
    course_vlm_url: str
    cloud_vlm: CloudVlm
    vocab: Vocab
    scene_synonyms: Dict[str, Tuple[str, ...]]
    tasks: Tuple[TaskTarget, ...]
    # Endpoint per arena; empty for a file with a single scoring.url.
    scoring_urls: Dict[str, str] = field(default_factory=dict)
    scoring_arena: str = ''           # the default arena; '' for scoring.url

    def scoring_url_for(self, arena: str) -> str:
        """Endpoint of an arena; '' means the file's default."""
        if not arena or arena == self.scoring_arena:
            return self.scoring_url
        if arena not in self.scoring_urls:
            known = sorted(self.scoring_urls) or ['none: single scoring.url']
            raise CompetitionError(
                f'arena {arena!r}: no scoring endpoint (known: '
                f'{", ".join(known)})')
        return self.scoring_urls[arena]


def load_competition(path: str) -> Competition:
    """Read and validate a competition.yaml file."""
    try:
        with open(path, encoding='utf-8') as f:
            data = yaml.safe_load(f)
    except OSError as e:
        raise CompetitionError(f'cannot read {path}: {e}') from e
    except yaml.YAMLError as e:
        raise CompetitionError(f'invalid YAML in {path}: {e}') from e
    return parse_competition(data)


def parse_competition(data: Any) -> Competition:
    """Validate already-parsed YAML data and build a Competition."""
    _check_keys(data, TOP_KEYS, set(), 'competition')
    vocab = _parse_vocab(data['vocab'])
    scoring_urls, scoring_arena, scoring_url = _parse_scoring(data['scoring'])
    _check_keys(data['vlm'], {'course', 'cloud'}, set(), 'vlm')
    _check_keys(data['vlm']['course'], {'url'}, set(), 'vlm.course')
    cloud = data['vlm']['cloud']
    _check_keys(cloud, {'provider', 'model', 'api_key_env'}, set(), 'vlm.cloud')

    return Competition(
        group_id=_group_id(data['group_id']),
        scoring_url=scoring_url,
        scoring_urls=scoring_urls,
        scoring_arena=scoring_arena,
        course_vlm_url=_url(data['vlm']['course']['url'], 'vlm.course.url'),
        cloud_vlm=CloudVlm(
            provider=_string(cloud['provider'], 'vlm.cloud.provider'),
            model=_string(cloud['model'], 'vlm.cloud.model'),
            api_key_env=_string(cloud['api_key_env'], 'vlm.cloud.api_key_env'),
        ),
        vocab=vocab,
        scene_synonyms=_parse_synonyms(data['scene_synonyms'], vocab),
        tasks=_parse_tasks(data['tasks'], vocab),
    )


def _parse_scoring(data: Any) -> Tuple[Dict[str, str], str, str]:
    """
    Return (urls per arena, default arena, default url).

    Either {url} (one endpoint) or {urls: {A: ..., B: ...}, arena: A}.
    """
    if isinstance(data, Mapping) and 'url' in data:
        _check_keys(data, {'url'}, set(), 'scoring')
        return {}, '', _url(data['url'], 'scoring.url')
    _check_keys(data, {'urls', 'arena'}, set(), 'scoring')
    if not isinstance(data['urls'], Mapping) or not data['urls']:
        raise CompetitionError('scoring.urls: must be a non-empty mapping')
    urls = {}
    for arena, url in data['urls'].items():
        if not isinstance(arena, str) or not ARENA_RE.match(arena):
            raise CompetitionError(
                f'scoring.urls: arena {arena!r} is not one capital letter')
        urls[arena] = _url(url, f'scoring.urls.{arena}')
    arena = data['arena']
    if arena not in urls:
        raise CompetitionError(
            f'scoring.arena: {arena!r} not in scoring.urls')
    return urls, arena, urls[arena]


def _parse_vocab(data: Any) -> Vocab:
    _check_keys(data, VOCAB_KEYS, set(), 'vocab')
    vocab = Vocab(**{key: _string_list(data[key], f'vocab.{key}')
                     for key in sorted(VOCAB_KEYS)})
    unsupported = set(vocab.task_types) - set(SUPPORTED_TASK_TYPES)
    if unsupported:
        raise CompetitionError(
            f'vocab.task_types: unsupported task types {sorted(unsupported)}')
    return vocab


def _parse_synonyms(data: Any, vocab: Vocab) -> Dict[str, Tuple[str, ...]]:
    if not isinstance(data, Mapping):
        raise CompetitionError('scene_synonyms: must be a mapping')
    synonyms = {}
    for scene, words in data.items():
        if scene not in vocab.scene_types:
            raise CompetitionError(
                f'scene_synonyms: unknown scene {scene!r}')
        synonyms[scene] = _string_list(words, f'scene_synonyms.{scene}')
    return synonyms


def _parse_tasks(data: Any, vocab: Vocab) -> Tuple[TaskTarget, ...]:
    if not isinstance(data, Mapping) or not data:
        raise CompetitionError('tasks: must be a non-empty mapping')
    return tuple(_parse_task(str(task_id), spec, vocab)
                 for task_id, spec in data.items())


def _parse_task(task_id: str, spec: Any, vocab: Vocab) -> TaskTarget:
    where = f'tasks.{task_id}'
    if not isinstance(spec, Mapping):
        raise CompetitionError(f'{where}: must be a mapping')
    task_type = spec.get('task_type')
    if task_type not in vocab.task_types:
        raise CompetitionError(
            f'{where}.task_type: {task_type!r} not in vocab.task_types')
    required, optional = TASK_KEYS[task_type]
    _check_keys(spec, required, optional, where)

    label = spec.get('label')
    scene_type = spec.get('scene_type')
    qr = spec.get('qr')

    if task_type in ('object', 'hazard'):
        labels = (vocab.object_labels if task_type == 'object'
                  else vocab.hazard_labels)
        if task_type == 'hazard':
            # v6.4: the hazard type may vary between arenas.
            labels = labels + (ANY,)
        _member(label, labels, f'{where}.label', f'vocab.{task_type}_labels'
                + (' or any' if task_type == 'hazard' else ''))
        if scene_type is not None:
            _member(scene_type, vocab.scene_types, f'{where}.scene_type',
                    'vocab.scene_types')
    elif task_type == 'survivor':
        _member(scene_type, vocab.scene_types + (ANY,),
                f'{where}.scene_type', 'vocab.scene_types or any')
        _member(qr, QR_LINKS, f'{where}.qr', 'with or without')

    return TaskTarget(task_id=task_id, task_type=task_type, label=label,
                      scene_type=scene_type, qr=qr)


def _check_keys(data: Any, required: set, optional: set, where: str) -> None:
    if not isinstance(data, Mapping):
        raise CompetitionError(f'{where}: must be a mapping')
    keys = set(data)
    missing = required - keys
    extra = keys - required - optional
    if missing:
        raise CompetitionError(f'{where}: missing keys {sorted(missing)}')
    if extra:
        raise CompetitionError(f'{where}: unknown keys {sorted(extra)}')


def _member(value: Any, allowed: Tuple[str, ...], where: str,
            allowed_name: str) -> None:
    if value not in allowed:
        raise CompetitionError(f'{where}: {value!r} not in {allowed_name}')


def _string(value: Any, where: str) -> str:
    if not isinstance(value, str) or not value.strip():
        raise CompetitionError(f'{where}: must be a non-empty string')
    return value


def _group_id(value: Any) -> str:
    group_id = _string(value, 'group_id')
    if not GROUP_ID_RE.match(group_id):
        raise CompetitionError(
            f'group_id: {group_id!r} is not group##_XXXX (booklet p. 9)')
    return group_id


def _url(value: Any, where: str) -> str:
    url = _string(value, where)
    if not url.startswith(URL_SCHEMES):
        raise CompetitionError(f'{where}: must start with http:// or https://')
    return url


def _string_list(value: Any, where: str) -> Tuple[str, ...]:
    if not isinstance(value, list) or not value:
        raise CompetitionError(f'{where}: must be a non-empty list')
    items = tuple(_string(v, f'{where}[{i}]') for i, v in enumerate(value))
    if len(set(items)) != len(items):
        raise CompetitionError(f'{where}: duplicate entries')
    return items
