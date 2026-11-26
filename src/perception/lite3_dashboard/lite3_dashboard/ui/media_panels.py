"""Stage 3 widgets: camera view, scene queries, QR log and topic health."""

import datetime
from typing import List, Optional, Sequence

from python_qt_binding.QtCore import Qt
from python_qt_binding.QtGui import QBrush, QColor, QImage, QPixmap
from python_qt_binding.QtWidgets import (
    QAbstractItemView, QButtonGroup, QHBoxLayout, QHeaderView, QLabel, QListWidget,
    QListWidgetItem, QPlainTextEdit, QRadioButton, QSplitter, QTableWidget,
    QTableWidgetItem, QVBoxLayout, QWidget)

from ..core.media import CameraFeed, ScenesAndQr, SurvivorLog, TopicStats
from ..core.model import format_age


def _table(headers: Sequence[str]) -> QTableWidget:
    t = QTableWidget(0, len(headers))
    t.setHorizontalHeaderLabels(list(headers))
    t.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeToContents)
    t.horizontalHeader().setStretchLastSection(True)
    t.setEditTriggers(QAbstractItemView.NoEditTriggers)
    t.verticalHeader().setVisible(False)
    return t


def _fill(t: QTableWidget, rows: List[List[str]]) -> None:
    t.setRowCount(len(rows))
    for r, values in enumerate(rows):
        for c, v in enumerate(values):
            item = t.item(r, c)
            if item is None:
                t.setItem(r, c, QTableWidgetItem(v))
            elif item.text() != v:
                item.setText(v)


def _pixmap(jpeg: bytes) -> Optional[QPixmap]:
    img = QImage.fromData(jpeg, 'JPG')
    if img.isNull():
        return None
    return QPixmap.fromImage(img)


class ScaledImage(QLabel):
    """A label that shows a pixmap scaled to fit, keeping its aspect ratio."""

    def __init__(self, placeholder: str) -> None:
        """Create the label with a placeholder text."""
        super().__init__(placeholder)
        self.setAlignment(Qt.AlignCenter)
        self.setMinimumSize(160, 120)
        self.setStyleSheet('background:#202020; color:#bbbbbb;')
        self._pix: Optional[QPixmap] = None

    def show_pixmap(self, pix: Optional[QPixmap], placeholder: str = '') -> None:
        """Show a pixmap, or the placeholder text if None."""
        self._pix = pix
        if pix is None:
            self.setPixmap(QPixmap())
            self.setText(placeholder)
        else:
            self._rescale()

    def _rescale(self) -> None:
        if self._pix is not None:
            self.setPixmap(self._pix.scaled(self.size(), Qt.KeepAspectRatio,
                                            Qt.SmoothTransformation))

    def resizeEvent(self, e) -> None:  # noqa: N802 (Qt override)
        """Rescale with the widget."""
        super().resizeEvent(e)
        self._rescale()


class CameraPanel(QWidget):
    """One camera at a time, or off (the default), with its cost shown."""

    def __init__(self, feed: CameraFeed, names: Sequence[str],
                 stale_after_s: float = 3.0) -> None:
        """Create the selector and the image."""
        super().__init__()
        self._feed = feed
        self._stale = stale_after_s
        self._shown_seq = -1
        lay = QVBoxLayout(self)
        lay.setContentsMargins(0, 0, 0, 0)
        bar = QHBoxLayout()
        bar.addWidget(QLabel('Camera:'))
        self._group = QButtonGroup(self)
        for name in ['off'] + list(names):
            b = QRadioButton(name)
            b.setChecked(name == 'off')
            b.toggled.connect(lambda on, n=name: on and self._select(n))
            self._group.addButton(b)
            bar.addWidget(b)
        bar.addStretch(1)
        lay.addLayout(bar)
        self.info = QLabel('off: no images are requested from the robot')
        lay.addWidget(self.info)
        self.image = ScaledImage('camera off')
        lay.addWidget(self.image, 1)

    def _select(self, name: str) -> None:
        self._feed.select(None if name == 'off' else name)
        self._shown_seq = -1
        self.image.show_pixmap(None, 'camera off' if name == 'off'
                               else f'waiting for {name} (about 1 frame per second)')

    def refresh(self, now: float) -> None:
        """Show a new frame if one arrived; update the cost line."""
        cam = self._feed.camera
        if cam is None:
            return
        frame = self._feed.latest()
        fps, kbs = self._feed.rate(now)
        if frame is None:
            self.info.setText(f'{cam}: no frame yet. Is the detector running with '
                              'publish_debug_image?')
            return
        age = now - frame.received_at
        stale = ' STALE' if age > self._stale else ''
        self.info.setText(f'{cam}: {fps:.1f} fps, {kbs:.0f} KB/s, last frame '
                          f'{format_age(age)} ago{stale}')
        if frame.seq != self._shown_seq:
            self._shown_seq = frame.seq
            pix = _pixmap(frame.jpeg)
            self.image.show_pixmap(pix, 'undecodable frame')


class ScenesTab(QWidget):
    """The last scene queries: mosaic sent and each backend's answer."""

    def __init__(self, scenes: ScenesAndQr) -> None:
        """Create the list, the mosaic and the answers."""
        super().__init__()
        self._scenes = scenes
        self._selected: Optional[int] = None
        self._shown: Optional[tuple] = None
        lay = QVBoxLayout(self)
        split = QSplitter(Qt.Horizontal)
        self.list = QListWidget()
        self.list.currentItemChanged.connect(self._on_pick)
        split.addWidget(self.list)
        right = QSplitter(Qt.Vertical)
        self.mosaic = ScaledImage('select a query')
        right.addWidget(self.mosaic)
        self.answers = QPlainTextEdit()
        self.answers.setReadOnly(True)
        right.addWidget(self.answers)
        split.addWidget(right)
        split.setSizes([220, 500])
        lay.addWidget(split)

    def _on_pick(self, item: Optional[QListWidgetItem], _old=None) -> None:
        self._selected = None if item is None else item.data(Qt.UserRole)
        self._shown = None

    def refresh(self, now: float) -> None:
        """Update the list and the selected query."""
        queries = self._scenes.queries()
        labels = [(q.request_id,
                   f'#{q.request_id} cell ({q.cell[0]}, {q.cell[1]}) '
                   f'{",".join(q.cameras)}  {format_age(now - q.received_at)} ago  '
                   f'{len(q.results)} answer(s)') for q in queries]
        if [self.list.item(i).text() for i in range(self.list.count())] != \
                [t for _, t in labels]:
            self.list.blockSignals(True)
            self.list.clear()
            for rid, text in labels:
                it = QListWidgetItem(text)
                it.setData(Qt.UserRole, rid)
                self.list.addItem(it)
                if rid == self._selected:
                    self.list.setCurrentItem(it)
            self.list.blockSignals(False)
        if self._selected is None and queries:
            self._selected = queries[0].request_id
            self.list.setCurrentRow(0)
        q = next((x for x in queries if x.request_id == self._selected), None)
        if q is None:
            return
        key = (q.request_id, len(q.results))
        if key == self._shown:
            return
        self._shown = key
        self.mosaic.show_pixmap(_pixmap(q.jpeg), 'no mosaic')
        lines = [f'Request #{q.request_id}, cell ({q.cell[0]}, {q.cell[1]}), '
                 f'views: {", ".join(q.cameras)}', '']
        if not q.results:
            lines.append('no answer yet')
        for r in q.results:
            if r.get('success'):
                lines += [f"{r.get('backend', '?')}: {r.get('scene_type', '?')} "
                          f"(conf {r.get('confidence', 0):.2f}, "
                          f"{r.get('latency_s', 0):.1f} s)",
                          f"  objects {r.get('objects', [])}, hazards "
                          f"{r.get('hazards', [])}, person {r.get('person')}, "
                          f"qr {r.get('qr')}",
                          f"  evidence: {r.get('evidence', '')}", '']
            else:
                lines += [f"{r.get('backend', '?')}: FAILED {r.get('error', '')}", '']
        self.answers.setPlainText('\n'.join(lines))


class QrTab(QWidget):
    """Decoded QR texts, newest first; stray codes flagged."""

    def __init__(self, scenes: ScenesAndQr) -> None:
        """Create the table."""
        super().__init__()
        self._scenes = scenes
        lay = QVBoxLayout(self)
        self.table = _table(['time', 'camera', 'text', 'note'])
        lay.addWidget(self.table)

    def refresh(self, now: float) -> None:
        """Update the table."""
        log = self._scenes.qr_log()
        _fill(self.table, [[
            datetime.datetime.fromtimestamp(q.received_at).strftime('%H:%M:%S'),
            q.camera, q.text, 'stray code, not a mission QR' if q.stray else '']
            for q in log])
        for r, q in enumerate(log):
            if q.stray:
                self.table.item(r, 3).setForeground(QBrush(QColor('#c62828')))


class SurvivorsTab(QWidget):
    """Survivor evidence per cell, and the recent sightings, newest first."""

    def __init__(self, survivors: SurvivorLog) -> None:
        """Create the per-cell table and the sightings log."""
        super().__init__()
        self._log = survivors
        lay = QVBoxLayout(self)
        split = QSplitter(Qt.Vertical)
        top = QWidget()
        tl = QVBoxLayout(top)
        tl.setContentsMargins(0, 0, 0, 0)
        tl.addWidget(QLabel('Per cell: detector sightings (valid / rejected), VLM boxes, '
                            'VLM scene answers "person visible" (yes / no), task'))
        self.cells = _table(['cell', 'detector ok', 'rejected', 'best score',
                             'VLM boxes', 'VLM scene yes/no', 'task', 'last seen',
                             'last reject reason'])
        tl.addWidget(self.cells)
        split.addWidget(top)
        bottom = QWidget()
        bl = QVBoxLayout(bottom)
        bl.setContentsMargins(0, 0, 0, 0)
        bl.addWidget(QLabel('Sightings (/perception/located), newest first'))
        self.recent = _table(['time', 'source', 'camera', 'class', 'score', 'cell',
                              'position', 'range', 'result'])
        bl.addWidget(self.recent)
        split.addWidget(bottom)
        split.setSizes([200, 300])
        lay.addWidget(split)

    def refresh(self, now: float, tasks=()) -> None:
        """Update both tables; tasks (TaskRow) name the survivor task per cell."""
        by_cell = {}
        for t in tasks:
            if t.task_type == 'survivor' and t.cell is not None:
                by_cell.setdefault(tuple(t.cell), []).append(
                    f'{t.task_id} {t.status_name}')
        cells = self._log.cells()
        _fill(self.cells, [[
            f'({c.cell[0]}, {c.cell[1]})', str(c.detector_valid), str(c.detector_rejected),
            f'{c.best_score:.2f}' if c.detector_valid else '-', str(c.vlm_boxes),
            f'{c.scene_yes} / {c.scene_no}', ', '.join(by_cell.get(c.cell, [])),
            format_age(now - c.last_seen) + ' ago' if c.last_seen else '-',
            c.last_reject] for c in cells])
        for r, c in enumerate(cells):
            hit = c.detector_valid or c.vlm_boxes or c.scene_yes
            self.cells.item(r, 0).setBackground(
                QBrush(QColor('#c8e6c9')) if hit else QBrush())
        recent = self._log.recent()
        _fill(self.recent, [[
            datetime.datetime.fromtimestamp(s.received_at).strftime('%H:%M:%S'),
            s.source, s.camera, s.class_name, f'{s.score:.2f}',
            '-' if s.cell is None else f'({s.cell[0]}, {s.cell[1]})',
            '-' if s.xy is None else f'({s.xy[0]:.2f}, {s.xy[1]:.2f})',
            f'{s.range_m:.1f} m', 'ok' if s.valid else f'REJECTED {s.reason}']
            for s in recent])
        for r, s in enumerate(recent):
            self.recent.item(r, 8).setForeground(
                QBrush(QColor('#2e7d32' if s.valid else '#c62828')))


class HealthTab(QWidget):
    """What the dashboard receives: rates, ages and its own bandwidth."""

    def __init__(self, stats: TopicStats) -> None:
        """Create the table."""
        super().__init__()
        self._stats = stats
        lay = QVBoxLayout(self)
        self.total = QLabel()
        lay.addWidget(self.total)
        lay.addWidget(QLabel('Rates of the heavy robot topics (lidar, cameras) are not '
                             'subscribed here: use "bringup.sh status" (Read).'))
        self.table = _table(['topic', 'msgs', 'Hz (10 s)', 'last', 'KB/s'])
        lay.addWidget(self.table)

    def refresh(self, now: float) -> None:
        """Update the table and the total."""
        rows = self._stats.rows(now)
        _fill(self.table, [[
            r.topic, str(r.count), f'{r.rate_hz:.1f}',
            format_age(r.age_s) if r.age_s is not None else 'never',
            '-' if r.kb_s is None else f'{r.kb_s:.1f}'] for r in rows])
        self.total.setText(f'Dashboard receives about {self._stats.total_kb_s(now):.0f} '
                           'KB/s of images and maps (other topics are small).')
