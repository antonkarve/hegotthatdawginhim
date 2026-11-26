"""P0 gate G5: competition.yaml loading and validation (core/competition.py)."""

import copy
import os

from lite3_perception.core.competition import (
    CompetitionError, load_competition, parse_competition)
import pytest
import yaml

SHIPPED = os.path.join(
    os.path.dirname(__file__), '..', 'config', 'competition.yaml')

VALID = {
    'group_id': 'group01_TEST',
    'scoring': {'url': 'http://127.0.0.1:8001/task_report'},
    'vlm': {
        'course': {'url': 'http://127.0.0.1:8000'},
    },
    'vocab': {
        'task_types': ['object', 'hazard', 'survivor', 'qr'],
        'scene_types': ['kitchen', 'clinic', 'cleaning_room'],
        'object_labels': ['medical_kit', 'food'],
        'hazard_labels': ['high_voltage', 'chemical'],
    },
    'scene_synonyms': {
        'kitchen': ['kitchen'],
        'cleaning_room': ['cleaning room', 'cleaning_room'],
    },
    'tasks': {
        'M01': {'task_type': 'object', 'label': 'medical_kit'},
        'M02': {'task_type': 'hazard', 'label': 'chemical',
                'scene_type': 'clinic'},
        'M03': {'task_type': 'survivor', 'scene_type': 'kitchen',
                'qr': 'with'},
        'M04': {'task_type': 'qr'},
        'M05': {'task_type': 'survivor', 'scene_type': 'any',
                'qr': 'without'},
    },
}


def variant(*edits):
    """Copy VALID and apply (path, value) edits; value None deletes the key."""
    data = copy.deepcopy(VALID)
    for path, value in edits:
        *parents, last = path.split('.')
        node = data
        for key in parents:
            node = node[key]
        if value is None:
            del node[last]
        else:
            node[last] = value
    return data


def test_shipped_file_loads():
    """The competition.yaml in config/ is valid and matches spec section 14."""
    comp = load_competition(SHIPPED)
    assert [t.task_id for t in comp.tasks] == ['M01', 'M02', 'M03', 'M04', 'M05']
    m01, m02, m03, _, m05 = comp.tasks
    assert (m01.task_type, m01.label) == ('object', 'hand_tools')
    assert (m02.task_type, m02.label) == ('hazard', 'any')
    assert (m03.task_type, m03.scene_type, m03.qr) == (
        'survivor', 'any', 'with')
    assert (m05.task_type, m05.scene_type, m05.qr) == (
        'survivor', 'any', 'without')
    assert comp.vocab.scene_types == (
        'clothes_shop', 'fitness_centre', 'kitchen', 'market', 'workshop',
        'clinic', 'cleaning_room', 'furniture_shop')
    assert 'medical_equipment' in comp.vocab.object_labels
    assert not hasattr(comp, 'cloud_vlm')


def test_old_cloud_section_is_ignored():
    """Truth-walk copies saved before 2026-11-26 still load; cloud unused."""
    comp = parse_competition(variant(
        ('vlm.cloud', {'provider': 'gemini', 'model': 'm',
                       'api_key_env': 'KEY'})))
    assert comp.course_vlm_url == 'http://127.0.0.1:8000'
    assert not hasattr(comp, 'cloud_vlm')


def test_valid_dict_parses_in_yaml_order():
    """Task order follows the file, since survivor tasks fill in order."""
    comp = parse_competition(copy.deepcopy(VALID))
    assert [t.task_id for t in comp.tasks] == ['M01', 'M02', 'M03', 'M04', 'M05']
    assert comp.tasks[1].scene_type == 'clinic'
    assert comp.tasks[3].label is None
    assert comp.scene_synonyms['cleaning_room'] == ('cleaning room',
                                                    'cleaning_room')


def test_hazard_label_any_accepted():
    """v6.4: M02's hazard type varies between arenas."""
    comp = parse_competition(variant(('tasks.M02.label', 'any')))
    assert comp.tasks[1].label == 'any'


def test_arena_endpoints():
    """scoring.urls with a default arena; other arenas by name."""
    data = copy.deepcopy(VALID)
    data['scoring'] = {'urls': {'A': 'http://h:8001/task_report_A',
                                'B': 'http://h:8001/task_report_B'},
                       'arena': 'A'}
    comp = parse_competition(data)
    assert comp.scoring_url == 'http://h:8001/task_report_A'
    assert comp.scoring_url_for('') == comp.scoring_url
    assert comp.scoring_url_for('B') == 'http://h:8001/task_report_B'
    with pytest.raises(CompetitionError):
        comp.scoring_url_for('C')


def test_single_url_has_no_arenas():
    """A file with one scoring.url serves only the default."""
    comp = parse_competition(copy.deepcopy(VALID))
    assert comp.scoring_url_for('') == 'http://127.0.0.1:8001/task_report'
    with pytest.raises(CompetitionError):
        comp.scoring_url_for('A')


def test_shipped_arenas():
    """The shipped file has the organisers' A and B endpoints, A first."""
    comp = load_competition(SHIPPED)
    assert comp.scoring_arena == 'A'
    assert comp.scoring_urls == {
        'A': 'http://192.168.10.141:8001/task_report_A',
        'B': 'http://192.168.10.141:8001/task_report_B'}


def test_round_trip_through_yaml(tmp_path):
    """load_competition reads a file written from the valid dictionary."""
    path = tmp_path / 'competition.yaml'
    path.write_text(yaml.safe_dump(VALID, sort_keys=False))
    assert load_competition(str(path)).group_id == 'group01_TEST'


REJECTED = {
    # Unknown values (the spec gate cases).
    'unknown object label': [('tasks.M01.label', 'bandage')],
    'hazard label from object list': [('tasks.M02.label', 'food')],
    'object label from hazard list': [('tasks.M01.label', 'chemical')],
    'unknown scene on object task': [('tasks.M01.scene_type', 'bedroom')],
    'unknown survivor scene': [('tasks.M03.scene_type', 'bedroom')],
    'unknown task type': [('tasks.M04.task_type', 'room')],
    'task type not in vocab': [
        ('vocab.task_types', ['object', 'hazard', 'survivor'])],
    'unsupported task type in vocab': [
        ('vocab.task_types', ['object', 'hazard', 'survivor', 'qr', 'room'])],
    # Task shape.
    'object without label': [('tasks.M01.label', None)],
    'label on survivor task': [('tasks.M03.label', 'food')],
    'field on qr task': [('tasks.M04.scene_type', 'kitchen')],
    'survivor without qr': [('tasks.M05.qr', None)],
    'invalid qr link': [('tasks.M05.qr', 'maybe')],
    'qr link on object task': [('tasks.M01.qr', 'with')],
    'from_qr retired': [('tasks.M05.scene_type', 'from_qr')],
    'fallback retired': [('tasks.M05.fallback', 'any')],
    'any label on object task': [('tasks.M01.label', 'any')],
    'no tasks': [('tasks', {})],
    'task not a mapping': [('tasks.M04', 'qr')],
    # File shape.
    'missing top-level key': [('scoring', None)],
    'unknown top-level key': [('mission', {})],
    'typo in task key': [('tasks.M01.lable', 'food')],
    'synonyms for unknown scene': [('scene_synonyms.bedroom', ['bedroom'])],
    'duplicate vocabulary entry': [
        ('vocab.object_labels', ['food', 'food'])],
    'empty vocabulary': [('vocab.hazard_labels', [])],
    'empty group id': [('group_id', '')],
    'non-string group id': [('group_id', 123)],
    'group id without PIN': [('group_id', 'group01')],
    'group id with short PIN': [('group_id', 'group01_A7K')],
    'group id with symbol in PIN': [('group_id', 'group01_A7-2')],
    'url without scheme': [('scoring.url', '192.168.10.141:8001')],
    'arena urls and url together': [
        ('scoring.urls', {'A': 'http://127.0.0.1:8001/task_report_A'})],
    'default arena without endpoint': [
        ('scoring', {'urls': {'A': 'http://127.0.0.1:8001/a'},
                     'arena': 'B'})],
    'arena name not a letter': [
        ('scoring', {'urls': {'left': 'http://127.0.0.1:8001/a'},
                     'arena': 'left'})],
    'arena url without scheme': [
        ('scoring', {'urls': {'A': '127.0.0.1:8001/a'}, 'arena': 'A'})],
    'no arena urls': [('scoring', {'urls': {}, 'arena': 'A'})],
    'missing course server': [('vlm.course', None)],
    'unknown vlm backend': [('vlm.openai', {'model': 'm'})],
}


@pytest.mark.parametrize('edits', REJECTED.values(), ids=REJECTED.keys())
def test_invalid_rejected(edits):
    """Each malformed or out-of-vocabulary file raises CompetitionError."""
    with pytest.raises(CompetitionError):
        parse_competition(variant(*edits))


@pytest.mark.parametrize('data', [None, [], 'text'], ids=['empty', 'list', 'str'])
def test_non_mapping_rejected(data):
    """A file that is not a mapping is rejected."""
    with pytest.raises(CompetitionError):
        parse_competition(data)


def test_missing_file_rejected(tmp_path):
    """A missing file gives CompetitionError, not OSError."""
    with pytest.raises(CompetitionError):
        load_competition(str(tmp_path / 'absent.yaml'))


def test_bad_yaml_rejected(tmp_path):
    """Unparseable YAML gives CompetitionError."""
    path = tmp_path / 'bad.yaml'
    path.write_text('tasks: [unclosed\n')
    with pytest.raises(CompetitionError):
        load_competition(str(path))
