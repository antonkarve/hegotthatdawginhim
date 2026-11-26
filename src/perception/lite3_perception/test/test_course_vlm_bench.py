"""tools/course_vlm_bench.py end to end against the mock course server."""

import json
import os
import subprocess
import sys

import cv2
from mock_vlm import GOOD, MockCourse
import numpy as np
import pytest

TOOL = os.path.join(os.path.dirname(__file__), '..', 'tools',
                    'course_vlm_bench.py')
BOX2D = json.dumps({'items': [{'label': 'food', 'scene_type': 'kitchen',
                               'box_2d': [100, 100, 500, 500]}]})
XYXY = json.dumps({'items': [{'label': 'food', 'scene_type': 'kitchen',
                              'box': [10, 10, 300, 200]}]})


@pytest.fixture
def images(tmp_path):
    folder = tmp_path / 'imgs'
    folder.mkdir()
    cv2.imwrite(str(folder / 'a.jpg'), np.full((720, 1280, 3), 90, np.uint8))
    return folder


def _run(*args):
    return subprocess.run([sys.executable, TOOL, *args], capture_output=True,
                          text=True, timeout=60)


def test_one_image_both_tests_both_formats(images, tmp_path):
    m = MockCourse()
    m.script = [('ok', GOOD), ('ok', BOX2D), ('ok', XYXY)]
    out = tmp_path / 'out'
    try:
        p = _run('--images', str(images), '--url', m.url, '--out', str(out))
    finally:
        m.close()
    assert p.returncode == 0, p.stderr
    cell, box2d, xyxy = m.requests
    assert all(r['image_size'] == (1024, 576) for r in m.requests)
    assert 'box_2d' in box2d['fields']['prompt']
    assert '1024 x 576' in xyxy['fields']['prompt']
    assert m.max_concurrent == 1
    rows = [json.loads(line) for line in open(out / 'replies.jsonl')]
    assert [(r['test'], r['format']) for r in rows] == [
        ('cell', ''), ('box', 'box2d'), ('box', 'xyxy_px')]
    assert rows[0]['valid'] and rows[0]['scene'] == 'kitchen'
    assert rows[0]['server_s'] == pytest.approx(0.01)
    assert rows[1]['n_placed'] == 1 and rows[1]['style'] == 'thousand'
    assert rows[2]['n_placed'] == 1 and rows[2]['style'] == 'thousand'
    s = json.load(open(out / 'summary.json'))
    assert s['groups']['box box2d 1024x768']['replies_with_boxes'] == 1
    assert s['groups']['cell 1024x768']['valid'] == 1
    assert len(os.listdir(out / 'overlays')) == 2
    assert 'replies with at least one in-range box 1/1' in \
        open(out / 'summary.txt').read()


def test_no_boxes_and_garbage_are_counted(images, tmp_path):
    m = MockCourse()
    m.script = [('ok', 'I see a kitchen with a stove.'), ('garbage',)]
    out = tmp_path / 'out'
    try:
        p = _run('--images', str(images), '--url', m.url, '--out', str(out),
                 '--tests', 'box')
    finally:
        m.close()
    assert p.returncode == 0, p.stderr
    s = json.load(open(out / 'summary.json'))['groups']
    assert s['box box2d 1024x768']['json_ok'] == 0
    assert s['box xyxy_px 1024x768']['answered'] == 0


def test_concurrency_probe_and_sizes(images, tmp_path):
    m = MockCourse()
    m.script = [('slow', 0.2, GOOD)]
    out = tmp_path / 'out'
    try:
        p = _run('--images', str(images), '--url', m.url, '--out', str(out),
                 '--tests', 'cell', '--sizes', '1024x768', '640x480',
                 '--concurrency', '3')
    finally:
        m.close()
    assert p.returncode == 0, p.stderr
    sizes = [r['image_size'] for r in m.requests[:2]]
    assert sizes == [(1024, 576), (640, 360)]
    assert m.max_concurrent == 3
    s = json.load(open(out / 'summary.json'))
    assert s['concurrency']['answered'] == 3
    assert set(s['groups']) == {'cell 1024x768', 'cell 640x480'}


def test_unreachable_server_stops_before_sending(images, tmp_path):
    p = _run('--images', str(images), '--url', 'http://127.0.0.1:9',
             '--out', str(tmp_path / 'out'))
    assert p.returncode == 1 and 'RI_network' in p.stderr


def test_dry_writes_frames_only(images, tmp_path):
    out = tmp_path / 'out'
    p = _run('--images', str(images), '--url', 'http://127.0.0.1:9',
             '--out', str(out), '--dry')
    assert p.returncode == 0, p.stderr
    assert sorted(os.listdir(out / 'frames')) == [
        'a_cell_1024x768.jpg', 'a_front_1024x768.jpg']
    assert not (out / 'replies.jsonl').read_text()


def test_sizes_above_the_server_limit_are_refused(images, tmp_path):
    p = _run('--images', str(images), '--out', str(tmp_path / 'o'),
             '--sizes', '1280x720', '--dry')
    assert p.returncode != 0 and '1024x768' in p.stderr


def test_pick_stops_keeps_every_scene_stop():
    sys.path.insert(0, os.path.dirname(TOOL))
    from course_vlm_bench import pick_stops
    stops = list(range(10))
    scene = [i in (2, 7) for i in stops]
    assert pick_stops(stops, scene, 4) == [0, 2, 5, 7]
    assert pick_stops(stops, scene, 1) == [2, 7]     # scenes beyond n
    assert pick_stops(stops, scene, 0) == stops
    assert pick_stops(stops, scene, 20) == stops


def test_export_then_run_from_samples(images, tmp_path):
    """--export writes frames and a manifest; --samples runs on them."""
    exp = tmp_path / 'exp'
    p = _run('--images', str(images), '--export', str(exp))
    assert p.returncode == 0, p.stderr
    manifest = json.load(open(exp / 'manifest.json'))
    assert manifest == [{'name': 'a', 'truth_scene': None,
                         'views': {'front': 'a_front.jpg'}}]
    manifest[0]['truth_scene'] = 'kitchen'
    json.dump(manifest, open(exp / 'manifest.json', 'w'))
    m = MockCourse()
    m.script = [('ok', GOOD)]
    out = tmp_path / 'out'
    try:
        p = _run('--samples', str(exp), '--url', m.url, '--out', str(out),
                 '--tests', 'cell')
    finally:
        m.close()
    assert p.returncode == 0, p.stderr
    assert m.requests[0]['image_size'] == (1024, 576)
    s = json.load(open(out / 'summary.json'))
    assert s['groups']['cell 1024x768']['scene_right'] == [1, 1]
