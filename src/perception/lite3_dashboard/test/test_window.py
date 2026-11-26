"""The window builds offscreen, refreshes, and shows probe and model data."""

import os

import pytest

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')

from python_qt_binding.QtWidgets import QApplication  # noqa: E402

from lite3_dashboard.core.commands import HostEnv, load_commands  # noqa: E402
from lite3_dashboard.core.model import RunModel  # noqa: E402
from lite3_dashboard.core.ssh import LocalTarget  # noqa: E402
from lite3_dashboard.ui.main_window import MainWindow  # noqa: E402

FAST = ('nav=1\nperception=1\ncameras=0\nrec=1\nai=0\nnav_since_boot=1\nready=1\n'
        'cpu=71.5\nmem=3000/5900\nload=4.2\n')
SLOW = 'commit=abc1234\ndirty=0\nvlm=200\nscoring=000\nscoring_mode=dry\n'


def test_window_shows_state(cfg, tmp_path):
    app = QApplication.instance() or QApplication([])
    cfg = {**cfg, 'log_dir': str(tmp_path),
           'poll': {**cfg['poll'], 'fast_period_s': 3600, 'slow_period_s': 3600}}
    model = RunModel()
    win = MainWindow(cfg, load_commands(cfg['commands']), HostEnv(str(tmp_path), 9),
                     LocalTarget().argv, model, 'test', clock=lambda: 2000.0)
    win._on_fast(True, FAST)
    win._on_slow(True, SLOW)
    model.on_mission_state(1, 2000.0)
    model.on_mission_start(1900.0, 2000.0)
    model.on_report('M01', 2000.0, task_type='object', label='food', status=2,
                    cell=(1, 0))
    model.on_alert('mission_control', 'ERROR', 'Nav2 goal failed', 2000.0)
    win._refresh()
    app.processEvents()
    f = win._f
    assert f['link'].text().startswith('NUC link ok')
    assert f['state'].text() == 'EXPLORING'
    assert f['clock'].text().startswith('run 01:40')
    assert f['scoring'].text() == 'scoring DRY RUN'
    # LIVE: the arena in use; amber if the selector names another.
    win._on_slow(True, SLOW.replace('scoring_mode=dry', 'scoring_mode=live')
                 + 'scoring_arena=A\n')
    win._refresh()
    assert win._arena_select.currentText() == 'A'
    assert f['scoring'].text() == 'scoring LIVE A'
    win._arena_select.setCurrentText('B')
    win._refresh()
    assert f['scoring'].text() == 'scoring LIVE A (selector B)'
    win._arena_select.setCurrentText('A')
    assert 'cpu 72%' in f['cpu'].text() or 'cpu 71%' in f['cpu'].text()
    assert f['vlm'].text() == 'VLM 200' and f['server'].text() == 'scoring srv 000'
    assert win._tasks.rowCount() == 1 and win._tasks.item(0, 7).text() == 'ACCEPTED'
    assert win._alerts.rowCount() == 1
    snap = win.snapshot()
    assert snap.run_in_progress and snap.nav_since_boot
    assert os.listdir(tmp_path)          # console log file created
    win.close()


def test_map_click_shows_cell(cfg, tmp_path):
    from python_qt_binding.QtCore import QPoint, Qt
    from python_qt_binding.QtTest import QTest

    from lite3_dashboard.core.arena import ArenaState, HintInfo

    app = QApplication.instance() or QApplication([])
    cfg = {**cfg, 'log_dir': str(tmp_path),
           'poll': {**cfg['poll'], 'fast_period_s': 3600, 'slow_period_s': 3600}}
    arena = ArenaState(1.02)
    arena.set_frame('map', (0.0, 0.0, 0.0))
    arena.set_map('map', 100, 60, 0.05, (-0.5, -1.5, 0.0), [0] * 6000)
    arena.set_robot((1.0, 0.0, 0.0), 2000.0)
    arena.on_hint(HintInfo(2, 2, (3, 0), (3, 0), (2.62, 0.02), 0.9, 1999.0))
    arena.set_terrain_cells([4, 0])
    win = MainWindow(cfg, load_commands(cfg['commands']), HostEnv(str(tmp_path), 9),
                     LocalTarget().argv, RunModel(), 'test', clock=lambda: 2000.0,
                     arena=arena)
    win.resize(1600, 1000)
    win.show()
    win._refresh()
    app.processEvents()
    assert win._hints.rowCount() == 1 and win._hints.item(0, 1).text() == 'stairs'
    view = win._map
    view.fit()
    # Click the centre of cell (3, 0).
    t = view.view_transform()
    from python_qt_binding.QtCore import QPointF
    pt = t.map(QPointF(3.06, 0.0))
    QTest.mouseClick(view, Qt.LeftButton, Qt.NoModifier, QPoint(int(pt.x()), int(pt.y())))
    app.processEvents()
    assert win._selected_cell == (3, 0)
    assert win._tabs.currentWidget() is win._cell_panel
    assert 'Hint 2: stairs' in win._cell_panel.toPlainText()
    # Paint with everything present (no exception).
    view.grab()
    win.close()


def test_camera_scenes_qr_health(cfg, tmp_path):
    import cv2
    import numpy as np
    from python_qt_binding.QtWidgets import QRadioButton

    from lite3_dashboard.core.media import CameraFeed, ScenesAndQr, TopicStats

    app = QApplication.instance() or QApplication([])
    cfg = {**cfg, 'log_dir': str(tmp_path),
           'poll': {**cfg['poll'], 'fast_period_s': 3600, 'slow_period_s': 3600}}
    feed, scenes, stats = CameraFeed(), ScenesAndQr(stray_qr=['J']), TopicStats()
    win = MainWindow(cfg, load_commands(cfg['commands']), HostEnv(str(tmp_path), 9),
                     LocalTarget().argv, RunModel(), 'test', clock=lambda: 2000.0,
                     feed=feed, scenes=scenes, stats=stats)
    win.show()
    ok, jpeg = cv2.imencode('.jpg', np.full((48, 64, 3), 120, np.uint8))
    assert ok
    # Camera off by default: nothing requested.
    assert feed.camera is None
    front = next(b for b in win._camera.findChildren(QRadioButton) if b.text() == 'front')
    front.setChecked(True)
    assert feed.camera == 'front'
    feed.on_frame('front', jpeg.tobytes(), 1.0, 1999.5)
    win._refresh()
    app.processEvents()
    assert win._camera.image.pixmap() is not None
    assert not win._camera.image.pixmap().isNull()
    assert 'front: ' in win._camera.info.text() and 'KB/s' in win._camera.info.text()
    # Scenes tab.
    scenes.on_request(4, (2, -1), ['front', 'left'], jpeg.tobytes(), 1990.0)
    scenes.on_result(4, {'backend': 'course', 'success': True, 'scene_type': 'clinic',
                         'confidence': 0.8, 'latency_s': 3.1})
    win._tabs.setCurrentWidget(win._scenes_tab)
    win._refresh()
    app.processEvents()
    assert win._scenes_tab.list.count() == 1
    assert 'course: clinic' in win._scenes_tab.answers.toPlainText()
    assert not win._scenes_tab.mosaic.pixmap().isNull()
    # QR tab flags the stray code.
    scenes.on_qr('left', 'J', 1995.0)
    win._tabs.setCurrentWidget(win._qr_tab)
    win._refresh()
    assert win._qr_tab.table.item(0, 3).text().startswith('stray')
    # Health tab.
    stats.on_message('/perception/debug/front/image/compressed', 1999.0, 2048)
    win._tabs.setCurrentWidget(win._health_tab)
    win._refresh()
    assert win._health_tab.table.rowCount() == 1
    off = next(b for b in win._camera.findChildren(QRadioButton) if b.text() == 'off')
    off.setChecked(True)
    assert feed.camera is None
    win.close()


def test_fit_ignores_a_large_slam_map(cfg, tmp_path):
    """Fit frames the robot and hints, not a map that spans the whole hall."""
    from lite3_dashboard.core.arena import ArenaState, HintInfo
    from lite3_dashboard.ui.map_view import MapView

    app = QApplication.instance() or QApplication([])
    arena = ArenaState(1.02)
    arena.set_frame('map', (0.0, 0.0, 0.0))
    arena.set_map('map', 740, 740, 0.05, (-18.0, -18.0, 0.0), [-1] * (740 * 740))
    for x in (0.0, 1.0, 2.0, 3.0):
        arena.set_robot((x, 1.0, 0.0), 1.0)
    arena.on_hint(HintInfo(1, 2, (4, 1), (4, 1), (4.1, 1.0), 0.9, 1.0))
    view = MapView()
    view.resize(900, 600)
    view.set_data(arena.snapshot(), RunModel().snapshot())
    view.fit()
    x0, y1 = view.to_arena(0, 0)
    x1, y0 = view.to_arena(900, 600)
    assert x0 > -3 and x1 < 8 and y0 > -4 and y1 < 6     # arena-sized, not 37 m
    assert x0 < 0 < 4.1 < x1
    app.processEvents()


def _fake_ws(tmp_path):
    import stat
    tools = tmp_path / 'ws' / 'src' / 'mission_nav' / 'tools'
    tools.mkdir(parents=True)
    rr = tools / 'run_robot.sh'
    rr.write_text('#!/bin/bash\necho "rr $*"\n')
    rr.chmod(rr.stat().st_mode | stat.S_IEXEC)
    (tmp_path / 'ws' / 'install').mkdir()
    (tmp_path / 'ws' / 'install' / 'setup.bash').write_text('')
    return HostEnv(str(tmp_path / 'ws'), 9)


def test_one_click_runs_without_dialogs(cfg, tmp_path):
    """GO runs on one click although its preconditions fail; notes go to the console."""
    import time

    from python_qt_binding.QtWidgets import QScrollArea

    import lite3_dashboard.ui.main_window as mw
    assert not hasattr(mw, 'QInputDialog') and not hasattr(mw, 'QMessageBox')
    app = QApplication.instance() or QApplication([])
    cfg = {**cfg, 'log_dir': str(tmp_path),
           'poll': {**cfg['poll'], 'fast_period_s': 3600, 'slow_period_s': 3600}}
    win = MainWindow(cfg, load_commands(cfg['commands']), _fake_ws(tmp_path),
                     LocalTarget().argv, RunModel(), 'test')
    win.resize(1900, 1060)
    win.show()
    win._refresh()
    app.processEvents()
    # Failed preconditions mark the button (no probe yet: stack not since boot).
    go = win._buttons['go']
    assert 'border' in go.styleSheet() and 'runs anyway' in go.toolTip()
    assert 'border' not in win._buttons['rr_status'].styleSheet()
    # Every button visible without scrolling at 1900 x 1060.
    scroll = [s for s in win.findChildren(QScrollArea)
              if s.widget() is not None and s.widget().findChildren(type(go))]
    assert scroll and scroll[0].verticalScrollBar().maximum() == 0
    for cid, b in win._buttons.items():
        assert b.isVisible() or cid.startswith('practice'), cid
    win._press('go')
    assert not go.isEnabled()                        # running
    win._press('go')                                 # second press: refused, no dialog
    deadline = time.time() + 10.0
    while win._running and time.time() < deadline:
        app.processEvents()
        time.sleep(0.02)
    text = win._console.toPlainText()
    assert '>>> GO (rr go)' in text and 'rr go' in text
    assert 'note: our stack has not started since the robot booted' in text
    assert 'not run: it is still running' in text
    assert '<<< GO (rr go): OK' in text and go.isEnabled()
    win.close()


def test_legend_and_survivors_tab(cfg, tmp_path):
    from lite3_dashboard.core.media import Sighting, SurvivorLog
    from lite3_dashboard.ui.legend import LEGEND

    app = QApplication.instance() or QApplication([])
    cfg = {**cfg, 'log_dir': str(tmp_path),
           'poll': {**cfg['poll'], 'fast_period_s': 3600, 'slow_period_s': 3600}}
    survivors = SurvivorLog()
    model = RunModel()
    win = MainWindow(cfg, load_commands(cfg['commands']), HostEnv(str(tmp_path), 9),
                     LocalTarget().argv, model, 'test', clock=lambda: 2000.0,
                     survivors=survivors)
    win.show()
    from python_qt_binding.QtWidgets import QLabel
    entries = sum(len(e) for _, e in LEGEND)
    texts = [w.text() for w in win._legend.findChildren(QLabel) if w.text()]
    assert len(texts) == entries + len(LEGEND)          # one per entry and per title
    assert 'curtain, on the cell side' in texts
    assert win._legend_button.menu() is not None
    survivors.on_detection(Sighting(1999.0, 'left', 'survivor', 0.82, (3, 2), (3.0, 2.1),
                                    2.4, True, ''))
    model.on_report('M05', 1999.0, task_type='survivor', scene_type='kitchen',
                    cell=(3, 2), status=6)
    win._tabs.setCurrentWidget(win._survivors_tab)
    win._refresh()
    app.processEvents()
    t = win._survivors_tab
    assert t.cells.rowCount() == 1 and t.cells.item(0, 0).text() == '(3, 2)'
    assert t.cells.item(0, 6).text() == 'M05 DRY_RUN'
    assert t.recent.rowCount() == 1 and t.recent.item(0, 8).text() == 'ok'
    win.close()


def test_status_tab(cfg, tmp_path):
    """Status tab after Cell: status-bar fields in full, latest rr status output."""
    import time

    app = QApplication.instance() or QApplication([])
    cfg = {**cfg, 'log_dir': str(tmp_path),
           'poll': {**cfg['poll'], 'fast_period_s': 3600, 'slow_period_s': 3600}}
    win = MainWindow(cfg, load_commands(cfg['commands']), _fake_ws(tmp_path),
                     LocalTarget().argv, RunModel(), 'test')
    win.show()
    win._on_fast(True, FAST)
    win._on_slow(True, SLOW)
    win._refresh()
    app.processEvents()
    tabs = [win._tabs.tabText(i) for i in range(win._tabs.count())]
    assert tabs.index('Status') == tabs.index('Cell') + 1
    rows = win._status_rows
    assert set(rows) == set(win._f)
    for key, label in rows.items():
        assert label.text().startswith(win._f[key].text()), key
    assert 'abc1234' in rows['commit'].text()
    # The scoring row carries the arena in use (LIVE) and the selector check.
    win._on_slow(True, SLOW.replace('scoring_mode=dry', 'scoring_mode=live')
                 + 'scoring_arena=A\n')
    win._arena_select.setCurrentText('B')
    win._refresh()
    assert rows['scoring'].text().startswith('scoring LIVE A (selector B)')
    win._arena_select.setCurrentText('A')
    win._press('rr_status')
    deadline = time.time() + 10.0
    while win._running and time.time() < deadline:
        app.processEvents()
        time.sleep(0.02)
    out = win._rr_status.toPlainText()
    assert 'OK' in out and 'rr status' in out
    win.close()


@pytest.mark.parametrize('cid,printed', [('reset', 'bringup reset'),
                                         ('reset_after_run', 'bringup reset --after-run')])
def test_reset_clears_the_last_run_at_the_marker(cfg, tmp_path, cid, printed):
    """Either RESET clears map, tasks, scenes, QR and survivors once the old stacks are gone."""
    import stat
    import time

    from lite3_dashboard.core.arena import ArenaState
    from lite3_dashboard.core.media import ScenesAndQr, Sighting, SurvivorLog

    app = QApplication.instance() or QApplication([])
    cfg = {**cfg, 'log_dir': str(tmp_path),
           'poll': {**cfg['poll'], 'fast_period_s': 3600, 'slow_period_s': 3600}}
    env = _fake_ws(tmp_path)
    tools = tmp_path / 'ws' / 'src' / 'perception' / 'lite3_perception' / 'tools'
    tools.mkdir(parents=True)
    flag = tmp_path / 'go_on'
    script = tools / 'bringup.sh'
    # Before the marker the dashboard must keep the old run; it waits for
    # the test to look, then prints the marker.
    script.write_text('#!/bin/bash\necho "bringup $*"\necho "== navigation (rr restart)"\n'
                      f'while [ ! -f {flag} ]; do sleep 0.05; done\n'
                      'echo "== perception nodes start (dry_run:=false)"\necho "RESET DONE"\n')
    script.chmod(script.stat().st_mode | stat.S_IEXEC)
    model, arena, scenes, survivors = RunModel(), ArenaState(), ScenesAndQr(), SurvivorLog()
    win = MainWindow(cfg, load_commands(cfg['commands']), env, LocalTarget().argv,
                     model, 'test', arena=arena, scenes=scenes, survivors=survivors)
    model.on_report('M05', 1.0, task_type='survivor', scene_type='kitchen', cell=(3, 2))
    model.on_mission_start(1.0, 1.0)
    arena.set_robot((1.0, 2.0, 0.0), 1.0)
    scenes.on_qr('left', 'Please help me.', 1.0)
    survivors.on_detection(Sighting(1.0, 'left', 'survivor', 0.8, (3, 2), (3.0, 2.1),
                                    2.4, True, ''))
    win._press(cid)
    deadline = time.time() + 2.0
    while time.time() < deadline:
        app.processEvents()
        time.sleep(0.02)
    assert model.snapshot().tasks and arena.snapshot().robot is not None
    flag.write_text('')
    deadline = time.time() + 10.0
    while win._running and time.time() < deadline:
        app.processEvents()
        time.sleep(0.02)
    m = model.snapshot()
    assert m.tasks == [] and m.mission_start is None
    assert arena.snapshot().robot is None and arena.snapshot().trail == []
    assert scenes.qr_log() == [] and survivors.cells() == []
    assert any('reset: map, trail' in a.text for a in m.alerts)
    assert printed in win._console.toPlainText()
    win.close()


def test_reporting_field(cfg, tmp_path):
    app = QApplication.instance() or QApplication([])
    cfg = {**cfg, 'log_dir': str(tmp_path),
           'poll': {**cfg['poll'], 'fast_period_s': 3600, 'slow_period_s': 3600}}
    model = RunModel()
    win = MainWindow(cfg, load_commands(cfg['commands']), HostEnv(str(tmp_path), 9),
                     LocalTarget().argv, model, 'test')
    win._refresh()
    assert win._f['reporting'].text() == 'reporting ?'
    for status in ('waiting for GO', 'on', 'off (operator)'):
        model.on_reporting(status, 1.0)
        win._refresh()
        app.processEvents()
        assert win._f['reporting'].text() == f'reporting {status}'
    assert win._status_rows['reporting'].text().startswith('reporting off (operator)')
    win.close()
