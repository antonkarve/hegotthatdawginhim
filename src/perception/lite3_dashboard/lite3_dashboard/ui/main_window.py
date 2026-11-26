"""Main window, stage 1: status bar, Tasks and Alerts tabs, commands and console."""

import datetime
import math
import os
import subprocess
import textwrap
import time
from typing import Callable, Dict, List, Mapping, Optional

from python_qt_binding.QtCore import Qt, QTimer
from python_qt_binding.QtGui import QBrush, QColor, QFont, QKeySequence, QTextCursor
from python_qt_binding.QtWidgets import (
    QAbstractItemView, QCheckBox, QComboBox, QFormLayout, QGridLayout, QGroupBox,
    QHBoxLayout, QHeaderView, QLabel, QLineEdit, QMainWindow, QPlainTextEdit, QPushButton,
    QMenu, QScrollArea, QShortcut, QSizePolicy, QSplitter, QTableWidget,
    QTableWidgetItem, QTabWidget, QToolButton, QVBoxLayout, QWidget, QWidgetAction)

from ..core import probe
from ..core.arena import ArenaSnapshot, ArenaState
from ..core.commands import Command, HostEnv, resolve
from ..core.media import CameraFeed, ScenesAndQr, SurvivorLog, TopicStats
from ..core.model import format_age, ModelSnapshot, run_clock, RunModel
from ..core.preconditions import decide, Snapshot, STATE_NAMES
from .legend import LegendWidget
from .map_view import MapView
from .media_panels import CameraPanel, HealthTab, QrTab, ScenesTab, SurvivorsTab
from .runner import ArgvFn, Probe, StepRun

GREEN, AMBER, RED, BLUE, GREY = '#2e7d32', '#ef8f00', '#c62828', '#1565c0', '#616161'

STATE_COLOURS = {'PAUSED': AMBER, 'MANUAL': AMBER, 'LAUNCH_ALIGN': BLUE,
                 'UNKNOWN': GREY}
TASK_COLOURS = {'ACCEPTED': GREEN, 'PENDING': '#f9a825', 'FAILING': AMBER,
                'REJECTED': RED, 'INVALID': RED, 'DRY_RUN': GREY, 'NONE': ''}
# The command panel: groups side by side, each filled down its columns, so
# every button is visible without scrolling at 1920 x 1080 (owner, 2026-11-26).
# (title, tiers in order, columns). The practice group, shown by its switch,
# is stacked under the first (shortest) group so it adds no width.
COMMAND_GROUPS = (
    ('Run and robot mode', ('motion', 'mode'), 2),
    ('Bring-up (red: LIVE scoring)', ('stack', 'live'), 3),
    ('Read and laptop', ('read',), 2),
)
# The reset (protocol step 3, bringup.sh reset, or reset --after-run for a new
# attempt after GO): the dashboard clears its own record of the last run when
# the script prints this line (old perception stopped, navigation restarted,
# new perception about to start).
RESET_COMMANDS = ('reset', 'reset_after_run')
RESET_CLEAR_MARKER = '== perception nodes start'
PRACTICE_GROUP = ('Practice only (NOT allowed in competition)', ('practice',), 1)
BUTTON_TEXT_WIDTH = 16      # characters per line before a label wraps
# The Status tab: the status bar's fields in full, with what each one is.
STATUS_ROWS = (('link', 'Link to the robot'), ('state', 'Mission state'),
               ('clock', 'Run clock'), ('launch', 'Launch status'),
               ('nav', 'Navigation stack'), ('perception', 'Perception stack'),
               ('cameras', 'Side cameras'), ('rec', 'Recording'),
               ('ai', 'AI gait (as rr last set it)'), ('scoring', 'Scoring mode'),
               ('reporting', 'Perception reporting (off until GO; operator switch)'),
               ('commit', 'Software commit'), ('vlm', 'VLM server'),
               ('server', 'Scoring server'), ('cpu', 'Robot CPU and memory'),
               ('ros', 'ROS messages'))


def _button_text(label: str, width: int = BUTTON_TEXT_WIDTH) -> str:
    """Wrap a label onto at most two lines (the tooltip has the full label)."""
    lines = textwrap.wrap(label, width, break_on_hyphens=False)
    if len(lines) <= 2:
        return '\n'.join(lines)
    return lines[0] + '\n' + ' '.join(lines[1:])


def _laptop_commit() -> str:
    here = os.path.dirname(os.path.realpath(__file__))
    try:
        out = subprocess.run(['git', '-C', here, 'log', '-1', '--format=%h'],
                             capture_output=True, text=True, timeout=3)
        return out.stdout.strip()
    except (OSError, subprocess.SubprocessError):
        return ''


class Field(QLabel):
    """One status-bar field: a coloured badge."""

    def __init__(self, text: str = '-') -> None:
        """Create the badge."""
        super().__init__(text)
        self.setMargin(4)
        self.setTextFormat(Qt.PlainText)

    def show_value(self, text: str, colour: str = '') -> None:
        """Set text and background colour ('' for none)."""
        self.setText(text)
        style = f'background:{colour}; color:white; ' if colour else ''
        self.setStyleSheet(style + 'border-radius:3px; font-weight:bold;')


class MainWindow(QMainWindow):
    """The dashboard window."""

    def __init__(self, cfg: Mapping, commands: List[Command], env: HostEnv,
                 argv_fn: ArgvFn, model: RunModel, target_name: str,
                 clock: Callable[[], float] = time.time,
                 arena: Optional[ArenaState] = None,
                 feed: Optional[CameraFeed] = None,
                 scenes: Optional[ScenesAndQr] = None,
                 stats: Optional[TopicStats] = None,
                 local_env: Optional[HostEnv] = None,
                 context: Optional[Mapping[str, str]] = None,
                 local_argv_fn: Optional[ArgvFn] = None,
                 survivors: Optional[SurvivorLog] = None) -> None:
        """Build the window; timers start at once."""
        super().__init__()
        self.setWindowTitle(f'Lite 3 dashboard - {target_name}')
        self.resize(1600, 1000)
        self._cfg = cfg
        self._commands = commands
        self._env = env
        self._argv_fn = argv_fn
        self._model = model
        self._arena = arena or ArenaState()
        self._feed = feed or CameraFeed()
        self._scenes = scenes or ScenesAndQr()
        self._stats = stats or TopicStats()
        self._survivors = survivors or SurvivorLog()
        self._local_env = local_env
        self._context = dict(context or {})
        self._local_argv_fn = local_argv_fn
        self._clock = clock
        self._selected_cell = None
        self._cell_text = ''
        self._ui_cfg = cfg.get('ui', {})
        self._fast: Optional[probe.FastStatus] = None
        self._slow: Optional[probe.SlowStatus] = None
        self._fast_ok_at = 0.0
        self._auto_requested = False
        self._running: Dict[int, StepRun] = {}
        self._reset_cleared: set = set()
        self._buttons: Dict[str, QPushButton] = {}
        self._tooltips: Dict[str, str] = {}
        self._marks: Dict[str, tuple] = {}
        self._param_edits: Dict[str, Dict[str, QLineEdit]] = {}
        self._laptop_commit = _laptop_commit()
        self._log_file = self._open_log()

        central = QWidget()
        root = QVBoxLayout(central)
        root.addWidget(self._build_status_bar())
        middle = QSplitter(Qt.Horizontal)
        middle.addWidget(self._build_map())
        right = QSplitter(Qt.Vertical)
        right.addWidget(self._build_tabs())
        cam_cfg = cfg.get('camera', {})
        self._camera = CameraPanel(self._feed, cam_cfg.get('names', ['front', 'left', 'right']),
                                   float(cam_cfg.get('stale_after_s', 3.0)))
        right.addWidget(self._camera)
        right.setSizes([380, 300])
        middle.addWidget(right)
        middle.setSizes([900, 700])
        split = QSplitter(Qt.Vertical)
        split.addWidget(middle)
        split.addWidget(self._build_bottom())
        split.setSizes([640, 360])
        root.addWidget(split, 1)
        self.setCentralWidget(central)

        stop = QShortcut(QKeySequence('F12'), self)
        stop.setContext(Qt.ApplicationShortcut)
        stop.activated.connect(lambda: self._press('stop'))

        poll = cfg.get('poll', {})
        host = cfg['hosts']['nuc']
        servers = cfg.get('servers', {})
        self._fast_probe = Probe(
            argv_fn, probe.fast_probe(host['logs_dir'], host['ai_state_file']),
            float(poll.get('fast_timeout_s', 8)), self._on_fast, self)
        self._slow_probe = Probe(
            argv_fn, probe.slow_probe(
                servers.get('vlm_health', ''), servers.get('scoring_health', ''),
                float(servers.get('health_timeout_s', 3)), host['logs_dir']),
            float(poll.get('slow_timeout_s', 15)), self._on_slow, self)
        self._link_lost_s = float(poll.get('link_lost_after_s', 12))
        self._timers = []
        for period, fn in ((poll.get('fast_period_s', 5), self._fast_probe.run),
                           (poll.get('slow_period_s', 30), self._slow_probe.run),
                           (self._ui_cfg.get('refresh_period_s', 0.2), self._refresh)):
            t = QTimer(self)
            t.timeout.connect(fn)
            t.start(int(float(period) * 1000))
            self._timers.append(t)
        QTimer.singleShot(0, self._fast_probe.run)
        QTimer.singleShot(0, self._slow_probe.run)
        self._log(f'dashboard started, target {target_name}, laptop commit '
                  f'{self._laptop_commit or "?"}\n')

    # ----- layout

    def _build_status_bar(self) -> QWidget:
        box = QWidget()
        grid = QGridLayout(box)
        grid.setContentsMargins(0, 0, 0, 0)
        names = ['link', 'state', 'clock', 'launch', 'ai', 'scoring', 'reporting',
                 'nav', 'perception', 'cameras', 'rec', 'commit', 'vlm', 'server',
                 'cpu', 'ros']
        self._f: Dict[str, Field] = {}
        for i, name in enumerate(names):
            f = Field()
            self._f[name] = f
            grid.addWidget(f, i // 8, i % 8)
        big = QFont()
        big.setPointSize(16)
        big.setBold(True)
        self._f['state'].setFont(big)
        self._f['launch'].setFont(big)
        return box

    def _build_map(self) -> QWidget:
        w = QWidget()
        lay = QVBoxLayout(w)
        lay.setContentsMargins(0, 0, 0, 0)
        bar = QHBoxLayout()
        fit = QPushButton('Fit')
        follow = QCheckBox('follow robot')
        bar.addWidget(fit)
        bar.addWidget(follow)
        legend = QToolButton()
        legend.setText('Legend')
        legend.setPopupMode(QToolButton.InstantPopup)
        menu = QMenu(legend)
        action = QWidgetAction(menu)
        self._legend = LegendWidget()
        action.setDefaultWidget(self._legend)
        menu.addAction(action)
        legend.setMenu(menu)
        self._legend_button = legend
        bar.addWidget(legend)
        bar.addWidget(QLabel('wheel: zoom, drag: pan, click: cell details, '
                             'double-click: fit'))
        bar.addStretch(1)
        lay.addLayout(bar)
        self._map = MapView(float(self._cfg.get('map', {}).get('hint_fade_s', 2.0)),
                            self._clock)
        fit.clicked.connect(self._map.fit)
        follow.toggled.connect(self._map.set_follow)
        self._map.cell_clicked.connect(self._on_cell_clicked)
        lay.addWidget(self._map, 1)
        return w

    def _build_tabs(self) -> QWidget:
        tabs = QTabWidget()
        self._tabs = tabs
        self._tasks = QTableWidget(0, 10)
        self._tasks.setHorizontalHeaderLabels(
            ['task', 'type', 'label', 'scene', 'cell', 'message', 'score', 'status',
             'changed', 'detail / attempts'])
        self._tasks.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeToContents)
        self._tasks.horizontalHeader().setStretchLastSection(True)
        self._tasks.setEditTriggers(QAbstractItemView.NoEditTriggers)
        tabs.addTab(self._tasks, 'Tasks')

        ha = QWidget()
        hl = QVBoxLayout(ha)
        hl.addWidget(QLabel('Hints (/perception/hints), newest first'))
        self._hints = self._table(['id', 'kind', 'near', 'far', 'position', 'conf',
                                   'age', 'seen'])
        hl.addWidget(self._hints, 2)
        hl.addWidget(QLabel('Attention requests (/perception/attention), open'))
        self._attn = self._table(['id', 'type', 'prio', 'cell', 'point', 'expires in',
                                  'reason'])
        hl.addWidget(self._attn, 1)
        tabs.addTab(ha, 'Hints / attention')

        self._cell_panel = QPlainTextEdit()
        self._cell_panel.setReadOnly(True)
        self._cell_panel.setPlainText('Click a cell on the map.')
        tabs.addTab(self._cell_panel, 'Cell')
        tabs.addTab(self._build_status_tab(), 'Status')

        alerts = QWidget()
        lay = QVBoxLayout(alerts)
        self._alert_filter = QLineEdit()
        self._alert_filter.setPlaceholderText('filter by node or text')
        lay.addWidget(self._alert_filter)
        self._alerts = QTableWidget(0, 4)
        self._alerts.setHorizontalHeaderLabels(['time', 'level', 'source', 'text'])
        self._alerts.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeToContents)
        self._alerts.horizontalHeader().setStretchLastSection(True)
        self._alerts.setEditTriggers(QAbstractItemView.NoEditTriggers)
        lay.addWidget(self._alerts)
        self._alerts_shown = -1
        tabs.addTab(alerts, 'Alerts / log')
        self._scenes_tab = ScenesTab(self._scenes)
        tabs.addTab(self._scenes_tab, 'Scenes')
        self._qr_tab = QrTab(self._scenes)
        tabs.addTab(self._qr_tab, 'QR')
        self._survivors_tab = SurvivorsTab(self._survivors)
        tabs.addTab(self._survivors_tab, 'Survivors')
        self._health_tab = HealthTab(self._stats)
        tabs.addTab(self._health_tab, 'Health')
        return tabs

    def _build_status_tab(self) -> QWidget:
        w = QWidget()
        lay = QVBoxLayout(w)
        form = QFormLayout()
        self._status_rows: Dict[str, QLabel] = {}
        for key, title in STATUS_ROWS:
            value = QLabel('-')
            value.setTextInteractionFlags(Qt.TextSelectableByMouse)
            value.setWordWrap(True)
            self._status_rows[key] = value
            form.addRow(title, value)
        lay.addLayout(form)
        bar = QHBoxLayout()
        bar.addWidget(QLabel('Latest "rr status" output'))
        again = QPushButton('Refresh')
        again.setToolTip('Runs rr status on the robot.')
        again.clicked.connect(lambda: self._press('rr_status'))
        bar.addWidget(again)
        bar.addStretch(1)
        lay.addLayout(bar)
        self._rr_status = QPlainTextEdit()
        self._rr_status.setReadOnly(True)
        self._rr_status.setPlainText('Not run yet: press Refresh or the rr status button.')
        lay.addWidget(self._rr_status, 1)
        self._rr_status_buf: Dict[int, str] = {}
        return w

    @staticmethod
    def _table(headers: List[str]) -> QTableWidget:
        t = QTableWidget(0, len(headers))
        t.setHorizontalHeaderLabels(headers)
        t.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeToContents)
        t.horizontalHeader().setStretchLastSection(True)
        t.setEditTriggers(QAbstractItemView.NoEditTriggers)
        t.verticalHeader().setVisible(False)
        return t

    def _on_cell_clicked(self, i: int, j: int) -> None:
        self._selected_cell = (i, j)
        self._cell_text = ''
        self._tabs.setCurrentWidget(self._cell_panel)
        self._refresh_cell(self._clock(), self._model.snapshot())

    def _build_bottom(self) -> QWidget:
        w = QWidget()
        lay = QHBoxLayout(w)
        left = QWidget()
        left_l = QVBoxLayout(left)
        left_l.setContentsMargins(0, 0, 0, 0)

        # Stop, the safety note and the practice switch share one row.
        top = QHBoxLayout()
        stop_cmd = next(c for c in self._commands if c.tier == 'stop')
        stop = QPushButton(f'{stop_cmd.label}   [F12]')
        stop.setMinimumHeight(48)
        stop.setMinimumWidth(300)
        stop.setStyleSheet(f'background:{RED}; color:white; font-size:20px; '
                           'font-weight:bold;')
        stop.clicked.connect(lambda: self._press(stop_cmd.id))
        self._buttons[stop_cmd.id] = stop
        top.addWidget(stop)
        self._stop_note = QLabel('The remote is the real stop.\nIf the link is red, '
                                 'use the remote.')
        top.addWidget(self._stop_note)
        top.addStretch(1)
        # The LIVE bring-ups post to this arena's scoring endpoint.
        scoring = self._cfg.get('scoring', {})
        arenas = [str(a) for a in scoring.get('arenas', ['A', 'B'])]
        top.addWidget(QLabel('LIVE scoring arena'))
        self._arena_select = QComboBox()
        self._arena_select.addItems(arenas)
        default = str(scoring.get('default_arena', arenas[0]))
        if default in arenas:
            self._arena_select.setCurrentText(default)
        self._arena_select.setToolTip(
            'Scoring endpoint for the LIVE bring-ups (arena:=). Facing the '
            'canteen: A left, B right. In competition either is evaluated. '
            'Takes effect at the next LIVE bring-up.')
        top.addWidget(self._arena_select)
        top.addSpacing(12)
        self._practice = QCheckBox('show practice-only commands')
        top.addWidget(self._practice)
        left_l.addLayout(top)

        groups_row = QWidget()
        gl = QHBoxLayout(groups_row)
        gl.setContentsMargins(0, 0, 0, 0)
        practice = self._command_group(*PRACTICE_GROUP)
        practice_h = 0
        for k, (title, tiers, columns) in enumerate(COMMAND_GROUPS):
            box = self._command_group(title, tiers, columns)
            if box is None:
                continue
            if k == 0 and practice is not None:
                column = QWidget()
                cl = QVBoxLayout(column)
                cl.setContentsMargins(0, 0, 0, 0)
                cl.addWidget(box)
                cl.addWidget(practice)
                cl.addStretch(1)
                practice_h = box.sizeHint().height() + practice.sizeHint().height() + 6
                practice.setVisible(False)
                self._practice.toggled.connect(practice.setVisible)
                gl.addWidget(column, columns)
            else:
                gl.addWidget(box, columns)
        # Only if the window is too small for the groups.
        scroll = QScrollArea()
        scroll.setWidget(groups_row)
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QScrollArea.NoFrame)
        # Tall enough for every button, the practice group included: the
        # splitter then gives the map the rest and the panel never scrolls.
        scroll.setMinimumHeight(max(groups_row.sizeHint().height(), practice_h) + 4)
        left_l.addWidget(scroll, 1)
        lay.addWidget(left, 2)

        console = QWidget()
        vl = QVBoxLayout(console)
        vl.setContentsMargins(0, 0, 0, 0)
        self._console = QPlainTextEdit()
        self._console.setReadOnly(True)
        self._console.setMaximumBlockCount(20000)
        mono = QFont('Monospace')
        mono.setStyleHint(QFont.TypeWriter)
        self._console.setFont(mono)
        title = QLabel('Console (saved to the log file; hover for its path)')
        title.setToolTip(self._log_path)
        vl.addWidget(title)
        vl.addWidget(self._console)
        lay.addWidget(console, 1)
        return w

    def _command_group(self, title: str, tiers, columns: int) -> Optional[QGroupBox]:
        """Return a group of buttons filled down its columns, or None if empty."""
        cmds = [c for t in tiers for c in self._commands if c.tier == t]
        if not cmds:
            return None
        box = QGroupBox(title)
        grid = QGridLayout(box)
        grid.setContentsMargins(4, 4, 4, 4)
        grid.setSpacing(3)
        rows = max(1, math.ceil(len(cmds) / columns))
        for k, c in enumerate(cmds):
            grid.addWidget(self._command_cell(c), k % rows, k // rows)
        grid.setRowStretch(rows, 1)
        return box

    def _command_cell(self, c: Command) -> QWidget:
        """Return one command's button, with its parameter fields if any."""
        cell = QWidget()
        row = QHBoxLayout(cell)
        row.setContentsMargins(0, 0, 0, 0)
        row.setSpacing(2)
        b = QPushButton(c.short or _button_text(c.label))
        b.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Preferred)
        self._tooltips[c.id] = self._tooltip(c)
        b.setToolTip(self._tooltips[c.id])
        b.setStyleSheet(self._button_style(c, False))
        b.clicked.connect(lambda _=False, cid=c.id: self._press(cid))
        self._buttons[c.id] = b
        row.addWidget(b, 1)
        edits = {}
        for p in c.params:
            e = QLineEdit(p.default)
            e.setPlaceholderText(p.name)
            e.setMaximumWidth(70 if p.kind == 'word' else 34)
            row.addWidget(e)
            edits[p.name] = e
        self._param_edits[c.id] = edits
        return cell

    @staticmethod
    def _button_style(c: Command, marked: bool) -> str:
        style = 'QPushButton { padding: 1px 4px; '
        if c.tier == 'live':
            style += f'color: {RED}; font-weight: bold; '
        elif c.tier == 'motion':
            style += 'font-weight: bold; '
        if marked:
            style += f'border: 2px solid {AMBER}; border-radius: 3px; '
        return style + '}'

    @staticmethod
    def _tooltip(c: Command) -> str:
        lines = [c.label, f'tier: {c.tier}', 'steps:'] + [f'  {k}: {t}' for k, t in c.steps]
        if c.requires:
            lines.append('requires: ' + ', '.join(c.requires))
        if c.note:
            lines.append(c.note)
        return '\n'.join(lines)

    # ----- console log

    def _open_log(self):
        base = os.path.expanduser(self._cfg.get('log_dir', '~/robot_logs'))
        day = datetime.datetime.now().strftime('%Y%m%d')
        stamp = datetime.datetime.now().strftime('%H%M%S')
        path = os.path.join(base, day, f'dashboard_{stamp}.log')
        try:
            os.makedirs(os.path.dirname(path), exist_ok=True)
            self._log_path = path
            return open(path, 'a', encoding='utf-8')
        except OSError:
            self._log_path = '(not saved: log folder not writable)'
            return None

    def _log(self, text: str) -> None:
        self._console.moveCursor(QTextCursor.End)
        self._console.insertPlainText(text)
        self._console.ensureCursorVisible()
        if self._log_file:
            self._log_file.write(text)
            self._log_file.flush()

    # ----- commands

    def snapshot(self) -> Snapshot:
        """Return the precondition snapshot from the probes and the model."""
        m = self._model.snapshot()
        f = self._fast or probe.FastStatus()
        return Snapshot(
            link_ok=self._link_ok(), nav_running=f.nav, nav_since_boot=f.nav_since_boot,
            rec_running=f.rec, mission_state=m.mission_state,
            mission_started=m.mission_start is not None,
            auto_requested=self._auto_requested, launch_seen=m.launch is not None)

    def _link_ok(self) -> bool:
        return self._fast_ok_at > 0 and \
            self._clock() - self._fast_ok_at < self._link_lost_s

    def _press(self, cid: str) -> None:
        """
        Run a command at once: one click, no dialog (owner, 2026-11-26).

        Failed preconditions do not stop it; they are noted in the console.
        Only the same command already running, or a parameter that does not
        validate, keeps it from starting (said in the console).
        """
        c = next(x for x in self._commands if x.id == cid)
        values = {n: e.text() for n, e in self._param_edits.get(cid, {}).items()}
        stamp = datetime.datetime.now().strftime('%H:%M:%S')
        try:
            context = {**self._context,
                       'date': datetime.datetime.now().strftime('%Y%m%d'),
                       'arena': self._arena_select.currentText()}
            steps = resolve(c, self._env, values, self._local_env, context)
        except ValueError as e:
            self._log(f'\n[{stamp}] {c.label}: not run: {e}\n')
            return
        if c.tier != 'stop' and any(r.command_id == cid for r in self._running.values()):
            self._log(f'\n[{stamp}] {c.label}: not run: it is still running\n')
            return
        notes: List[str] = []
        if c.tier != 'stop':
            d = decide(c, self.snapshot())
            notes = d.blockers + d.warnings
        self._start(c, steps, notes)

    def _start(self, c: Command, steps, notes: Optional[List[str]] = None) -> None:
        run = StepRun(steps, self._argv_fn, c.timeout_s, fresh=(c.tier == 'stop'),
                      local_argv_fn=self._local_argv_fn,
                      parent=self)
        run.command_id = c.id
        self._running[run.run_id] = run
        if c.tier != 'stop':
            self._buttons[c.id].setEnabled(False)
        stamp = datetime.datetime.now().strftime('%H:%M:%S')
        self._log(f'\n[{stamp}] >>> {c.label} (#{run.run_id})\n')
        for n in notes or []:
            self._log(f'    note: {n}\n')
        run.output.connect(lambda _rid, text: self._log(text))
        if c.id == 'rr_status':
            self._rr_status_buf[run.run_id] = ''
            run.output.connect(self._on_rr_status_output)
        if c.id in RESET_COMMANDS:
            self._reset_cleared.discard(run.run_id)
            run.output.connect(self._on_reset_output)
        run.finished.connect(lambda rid, ok, summary, cmd=c: self._finished(
            cmd, rid, ok, summary))
        run.start()

    def _on_reset_output(self, rid: int, text: str) -> None:
        """
        Clear the last run's drawing and logs once the reset has replaced it.

        At RESET_CLEAR_MARKER the old perception nodes are stopped and
        navigation has restarted, so everything shown so far belongs to the
        last run, and what follows (the new reporter's reports and status)
        to the new one. Not at the press: the old stacks still publish then.
        """
        if RESET_CLEAR_MARKER not in text or rid in self._reset_cleared:
            return
        self._reset_cleared.add(rid)
        self.clear_run()

    def clear_run(self) -> None:
        """Forget the last run's map, trail, tasks, scenes, QR and survivors."""
        self._arena.clear_run()
        self._model.clear_run()
        self._scenes.clear()
        self._survivors.clear()
        self._model.on_alert('dashboard', 'WARN', 'reset: map, trail, tasks, '
                             'scenes, QR and survivors of the last run cleared',
                             self._clock())

    def _on_rr_status_output(self, rid: int, text: str) -> None:
        if rid in self._rr_status_buf:
            self._rr_status_buf[rid] += text

    def _finished(self, c: Command, rid: int, ok: bool, summary: str) -> None:
        self._running.pop(rid, None)
        if rid in self._rr_status_buf:
            stamp = datetime.datetime.now().strftime('%H:%M:%S')
            self._rr_status.setPlainText(
                f'[{stamp}] {"OK" if ok else "FAILED"}, {summary}\n\n'
                + self._rr_status_buf.pop(rid))
        self._buttons[c.id].setEnabled(True)
        stamp = datetime.datetime.now().strftime('%H:%M:%S')
        self._log(f'[{stamp}] <<< {c.label}: {"OK" if ok else "FAILED"}, {summary}\n')
        if ok and c.id == 'auto_mode':
            self._auto_requested = True
        if ok and c.id in ('manual_takeover', 'lite3_manual'):
            self._auto_requested = False
        if ok and c.after:
            self._log(f'    next: {c.after}\n')
        self._fast_probe.run()

    # ----- probes

    def _on_fast(self, ok: bool, text: str) -> None:
        if ok:
            self._fast = probe.parse_fast(text)
            self._fast_ok_at = self._clock()

    def _on_slow(self, ok: bool, text: str) -> None:
        if ok:
            self._slow = probe.parse_slow(text)

    # ----- refresh

    def _refresh(self) -> None:
        now = self._clock()
        m = self._model.snapshot()
        a = self._arena.snapshot()
        self._refresh_status(now, m)
        self._refresh_tasks(now, m)
        self._refresh_alerts(m)
        self._map.set_data(a, m)
        self._refresh_hints(now, a)
        self._refresh_cell(now, m)
        self._camera.refresh(now)
        # Only the visible tab: the others refresh when shown.
        current = self._tabs.currentWidget()
        for tab in (self._scenes_tab, self._qr_tab, self._health_tab):
            if tab is current:
                tab.refresh(now)
        if self._survivors_tab is current:
            self._survivors_tab.refresh(now, m.tasks)
        self._mark_buttons()

    def _mark_buttons(self) -> None:
        """Mark buttons whose preconditions fail (amber border; reasons in the tooltip)."""
        snap = self.snapshot()
        for c in self._commands:
            if c.tier == 'stop':
                continue
            reasons = tuple(decide(c, snap).blockers)
            if self._marks.get(c.id) == reasons:
                continue
            self._marks[c.id] = reasons
            b = self._buttons[c.id]
            b.setStyleSheet(self._button_style(c, bool(reasons)))
            tip = self._tooltips[c.id]
            if reasons:
                tip += ('\n\nNote (runs anyway on click):\n- '
                        + '\n- '.join(reasons))
            b.setToolTip(tip)

    def _refresh_status(self, now: float, m: ModelSnapshot) -> None:
        f, s = self._f, self._slow
        fs = self._fast or probe.FastStatus()
        if self._link_ok():
            f['link'].show_value(f'NUC link ok ({format_age(now - self._fast_ok_at)})',
                                 GREEN)
        else:
            f['link'].show_value('NUC LINK DOWN: use the remote', RED)

        name = STATE_NAMES.get(m.mission_state, '?') if m.mission_state is not None \
            else 'no /mission/state'
        default = GREEN if m.mission_state else GREY
        f['state'].show_value(name, STATE_COLOURS.get(name, default))
        clock = run_clock(m.mission_start, now, float(self._ui_cfg.get('run_length_s', 360)))
        f['clock'].show_value(f'run {clock}' if clock else 'run not started')
        if m.launch:
            lname = m.launch.status_name
            err = '' if m.launch.error_px != m.launch.error_px else \
                f' {m.launch.error_px:+.0f}px'
            f['launch'].show_value(f'launch {lname}{err}',
                                   {'ALIGNED': GREEN, 'FAILED': RED}.get(lname, ''))
            f['launch'].setToolTip(m.launch.reason)
        else:
            f['launch'].show_value('launch -')
        rep = m.reporting
        f['reporting'].show_value(
            f'reporting {rep}' if rep else 'reporting ?',
            {'on': GREEN, 'off (operator)': AMBER}.get(rep or '', GREY))

        def flag(key: str, label: str, value, on: str = GREEN, off: str = GREY) -> None:
            if value is None:
                f[key].show_value(f'{label} ?')
            else:
                f[key].show_value(f'{label} {"on" if value else "off"}',
                                  on if value else off)

        flag('nav', 'nav', fs.nav)
        if fs.nav and fs.ready is False:
            f['nav'].show_value('nav starting', AMBER)
        flag('perception', 'perception', fs.perception)
        flag('cameras', 'side cams', fs.cameras)
        flag('rec', 'rec', fs.rec, on=RED)
        flag('ai', 'AI (rr file)', fs.ai, on=BLUE)
        f['ai'].setToolTip('As last commanded by rr; lite3_eai/lite3_xai do not '
                           'update it.')
        if fs.nav_since_boot is False:
            f['nav'].setToolTip('Our stack has not started since boot: no aliases.')
        if fs.cpu_pct is not None:
            colour = RED if fs.cpu_pct > 90 else AMBER if fs.cpu_pct > 75 else ''
            f['cpu'].show_value(f'NUC cpu {fs.cpu_pct:.0f}% load {fs.load or 0:.1f} '
                                f'mem {fs.mem}', colour)
        else:
            f['cpu'].show_value('NUC cpu ?')
        if s:
            mode = {'dry': ('scoring DRY RUN', GREY), 'live': ('scoring LIVE', RED)}
            text, colour = mode.get(s.scoring_mode, ('scoring ?', ''))
            if s.scoring_mode == 'live':
                text += f' {s.scoring_arena or "?"}'
                if s.scoring_arena != self._arena_select.currentText():
                    text += f' (selector {self._arena_select.currentText()})'
                    colour = AMBER
            f['scoring'].show_value(text, colour)
            same = s.commit and s.commit == self._laptop_commit
            f['commit'].show_value(
                f'robot {s.commit or "?"}' + ('' if same else f' / laptop '
                                              f'{self._laptop_commit or "?"}')
                + (f' ({s.dirty} modified)' if s.dirty else ''),
                '' if same and not s.dirty else AMBER)
            for key, label, code in (('vlm', 'VLM', s.vlm_http),
                                     ('server', 'scoring srv', s.scoring_http)):
                okv = probe.http_ok(code)
                f[key].show_value(f'{label} {code or "?"}' if okv is not None
                                  else f'{label} ?',
                                  '' if okv is None else GREEN if okv else RED)
        age = now - m.last_message_at if m.last_message_at else None
        f['ros'].show_value(f'ROS {m.messages} msgs, last {format_age(age)} ago',
                            GREY if age is None else '')
        for key, label in self._status_rows.items():
            tip = f[key].toolTip()
            label.setText(f[key].text() + (f'  ({tip})' if tip else ''))

    def _refresh_tasks(self, now: float, m: ModelSnapshot) -> None:
        t = self._tasks
        t.setRowCount(len(m.tasks))
        for r, row in enumerate(m.tasks):
            cell = '' if row.cell is None else f'({row.cell[0]}, {row.cell[1]})'
            detail = row.detail
            if row.attempts is not None:
                detail = f'{detail} [attempts {row.attempts}]'.strip()
            values = [row.task_id, row.task_type, row.label, row.scene_type, cell,
                      row.message, f'{row.score:.2f}', row.status_name,
                      format_age(now - row.changed_at) + ' ago', detail]
            for c, v in enumerate(values):
                item = t.item(r, c)
                if item is None:
                    item = QTableWidgetItem()
                    t.setItem(r, c, item)
                if item.text() != v:
                    item.setText(v)
            colour = TASK_COLOURS.get(row.status_name, '')
            status_item = t.item(r, 7)
            status_item.setBackground(QBrush(QColor(colour)) if colour else QBrush())
            if row.payload:
                t.item(r, 9).setToolTip(row.payload)

    @staticmethod
    def _fill(t: QTableWidget, rows: List[List[str]]) -> None:
        t.setRowCount(len(rows))
        for r, values in enumerate(rows):
            for c, v in enumerate(values):
                item = t.item(r, c)
                if item is None:
                    t.setItem(r, c, QTableWidgetItem(v))
                elif item.text() != v:
                    item.setText(v)

    def _refresh_hints(self, now: float, a: ArenaSnapshot) -> None:
        hints = sorted(a.hints, key=lambda h: -h.received_at)
        self._fill(self._hints, [[
            str(h.hint_id), h.kind_name, str(h.near), str(h.far),
            f'({h.position[0]:.2f}, {h.position[1]:.2f})', f'{h.confidence:.2f}',
            format_age(now - h.received_at), str(h.count)] for h in hints])
        self._fill(self._attn, [[
            str(x.request_id), x.type_name, str(x.priority),
            str(x.target) if x.target else '-',
            f'({x.point[0]:.2f}, {x.point[1]:.2f})' if x.point else '-',
            format_age(x.expires_at - now), x.reason] for x in a.attention])

    def _refresh_cell(self, now: float, m: ModelSnapshot) -> None:
        if self._selected_cell is None:
            return
        text = '\n'.join(self._arena.cell_detail(self._selected_cell, m.tasks, now))
        if text != self._cell_text:
            self._cell_text = text
            self._cell_panel.setPlainText(text)

    def _refresh_alerts(self, m: ModelSnapshot) -> None:
        text = self._alert_filter.text().strip().lower()
        rows = [a for a in reversed(m.alerts)
                if not text or text in a.source.lower() or text in a.text.lower()]
        key = (len(m.alerts), m.alerts[-1].received_at if m.alerts else 0, text)
        if key == self._alerts_shown:
            return
        self._alerts_shown = key
        t = self._alerts
        t.setRowCount(len(rows))
        for r, a in enumerate(rows):
            when = datetime.datetime.fromtimestamp(a.received_at).strftime('%H:%M:%S')
            for c, v in enumerate((when, a.level, a.source, a.text)):
                t.setItem(r, c, QTableWidgetItem(v))
            if a.level in ('ERROR', 'FATAL', 'ALERT'):
                t.item(r, 1).setBackground(QBrush(QColor(RED)))

    def closeEvent(self, event) -> None:  # noqa: N802 (Qt override)
        """Close the log file on exit."""
        for t in self._timers:
            t.stop()
        self._fast_probe.abort()
        self._slow_probe.abort()
        for run in list(self._running.values()):
            run.kill()
        if self._log_file:
            self._log_file.close()
        super().closeEvent(event)
