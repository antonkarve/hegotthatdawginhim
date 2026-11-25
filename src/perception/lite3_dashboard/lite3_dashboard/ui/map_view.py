"""
Top-down arena map: /map, cell grid, robot and trail, hints, tasks, markers.

Drawn in the arena frame with +x to the right and +y up, as in perception's
contract sample layout. Wheel zooms about the cursor, drag pans, double-click
fits, click selects a cell.
"""

import math
import time
from typing import Callable, Optional, Tuple

from python_qt_binding.QtCore import QPointF, QRectF, Qt, Signal
from python_qt_binding.QtGui import (QBrush, QColor, QFont, QImage, QPainter, QPainterPath,
                                     QPen, QPolygonF, QTransform)
from python_qt_binding.QtWidgets import QWidget

from ..core.arena import (apply, ArenaSnapshot, cell_centre, cell_of, compose, hint_shape,
                          M_CUBE, M_CUBE_LIST, M_CYLINDER, M_LINE_LIST, M_LINE_STRIP,
                          M_POINTS, M_SPHERE, M_SPHERE_LIST, M_TEXT, Marker2D,
                          side_segment)
from ..core.model import ModelSnapshot

TASK_COLOURS = {'ACCEPTED': '#2e7d32', 'PENDING': '#f9a825', 'FAILING': '#ef8f00',
                'REJECTED': '#c62828', 'INVALID': '#c62828', 'DRY_RUN': '#757575'}
HINT_COLOURS = {1: '#8e24aa', 2: '#6d4c41', 3: '#ef6c00', 4: '#00897b', 5: '#d32f2f',
                0: '#9e9e9e'}


def _qc(rgba, alpha_scale: float = 1.0) -> QColor:
    r, g, b, a = rgba
    return QColor.fromRgbF(min(max(r, 0.0), 1.0), min(max(g, 0.0), 1.0),
                           min(max(b, 0.0), 1.0), min(max(a * alpha_scale, 0.0), 1.0))


class MapView(QWidget):
    """The arena map widget."""

    cell_clicked = Signal(int, int)

    def __init__(self, hint_fade_s: float = 2.0,
                 clock: Callable[[], float] = time.time) -> None:
        """Create the view; set_data() feeds it."""
        super().__init__()
        self.setMinimumSize(400, 300)
        self.setMouseTracking(True)
        self._clock = clock
        self._fade_s = hint_fade_s
        self._arena = ArenaSnapshot()
        self._run = ModelSnapshot()
        self._scale = 80.0                   # pixels per metre
        self._centre = (2.0, 0.0)            # arena point at the widget centre
        self._follow = False
        self._fitted = False
        self._selected: Optional[Tuple[int, int]] = None
        self._hover: Optional[Tuple[float, float]] = None
        self._drag: Optional[QPointF] = None
        self._drag_moved = False
        self._image_cache: Tuple[int, Optional[QImage]] = (-1, None)

    # ----- data and view state

    def set_data(self, arena: ArenaSnapshot, run: ModelSnapshot) -> None:
        """Take a new snapshot and repaint."""
        self._arena, self._run = arena, run
        if self._follow and arena.robot:
            self._centre = (arena.robot[0], arena.robot[1])
        if not self._fitted and (arena.map or arena.robot):
            self.fit()
        self.update()

    def set_follow(self, on: bool) -> None:
        """Keep the robot at the centre."""
        self._follow = on
        self.update()

    def select(self, cell: Optional[Tuple[int, int]]) -> None:
        """Highlight a cell."""
        self._selected = cell
        self.update()

    def fit(self) -> None:
        """
        Zoom to where things happen: the robot, its trail, hints, tasks and attention.

        The SLAM map often reaches far past the arena (the lidar sees the hall),
        so its bounds are used only when nothing else is known yet.
        """
        a = self._arena
        pts = list(a.trail) + ([a.robot[:2]] if a.robot else [])
        pts += [h.position for h in a.hints]
        pts += [cell_centre(t.cell, a.pitch) for t in self._run.tasks if t.cell]
        pts += [cell_centre(x.target, a.pitch) for x in a.attention if x.target]
        if pts:
            xs = [p[0] for p in pts]
            ys = [p[1] for p in pts]
            margin = a.pitch
        else:
            bounds = self._map_bounds() or (-0.6, -1.6, 4.6, 1.6)
            xs, ys = [bounds[0], bounds[2]], [bounds[1], bounds[3]]
            margin = 0.2
        x0, x1 = min(xs) - margin, max(xs) + margin
        y0, y1 = min(ys) - margin, max(ys) + margin
        self._centre = ((x0 + x1) / 2.0, (y0 + y1) / 2.0)
        w, h = max(self.width(), 100), max(self.height(), 100)
        self._scale = max(10.0, min(400.0, min(w / (x1 - x0), h / (y1 - y0))))
        self._fitted = True
        self.update()

    def _map_bounds(self):
        m = self._arena.map
        if m is None:
            return None
        base = self._arena.frames.get(m.frame)
        if base is None:
            return None
        pose = compose(base, m.origin)
        corners = [apply(pose, cx, cy) for cx, cy in (
            (0, 0), (m.width * m.resolution, 0), (0, m.height * m.resolution),
            (m.width * m.resolution, m.height * m.resolution))]
        xs = [c[0] for c in corners]
        ys = [c[1] for c in corners]
        return (min(xs), min(ys), max(xs), max(ys))

    def view_transform(self) -> QTransform:
        """Return arena metres -> widget pixels (+x right, +y up)."""
        s = self._scale
        cx, cy = self._centre
        return QTransform(s, 0, 0, -s, self.width() / 2.0 - s * cx, self.height() / 2.0 + s * cy)

    def to_arena(self, px: float, py: float) -> Tuple[float, float]:
        """Return the arena point under a widget pixel."""
        s = self._scale
        cx, cy = self._centre
        return (cx + (px - self.width() / 2.0) / s, cy - (py - self.height() / 2.0) / s)

    # ----- mouse

    def wheelEvent(self, e) -> None:  # noqa: N802 (Qt override)
        """Zoom about the cursor."""
        pos = e.pos()
        before = self.to_arena(pos.x(), pos.y())
        factor = 1.2 if e.angleDelta().y() > 0 else 1 / 1.2
        self._scale = max(10.0, min(600.0, self._scale * factor))
        after = self.to_arena(pos.x(), pos.y())
        self._centre = (self._centre[0] + before[0] - after[0],
                        self._centre[1] + before[1] - after[1])
        self.update()

    def mousePressEvent(self, e) -> None:  # noqa: N802
        """Start a drag or a click."""
        if e.button() == Qt.LeftButton:
            self._drag = e.pos()
            self._drag_moved = False

    def mouseMoveEvent(self, e) -> None:  # noqa: N802
        """Pan while dragging; track the hovered point."""
        self._hover = self.to_arena(e.pos().x(), e.pos().y())
        if self._drag is not None:
            d = e.pos() - self._drag
            if abs(d.x()) + abs(d.y()) > 3:
                self._drag_moved = True
            if self._drag_moved:
                self._follow = False
                self._centre = (self._centre[0] - d.x() / self._scale,
                                self._centre[1] + d.y() / self._scale)
                self._drag = e.pos()
        self.update()

    def mouseReleaseEvent(self, e) -> None:  # noqa: N802
        """Select the cell under the cursor on a release without a drag."""
        if e.button() == Qt.LeftButton and self._drag is not None and not self._drag_moved:
            x, y = self.to_arena(e.pos().x(), e.pos().y())
            cell = cell_of(x, y, self._arena.pitch)
            self.select(cell)
            self.cell_clicked.emit(cell[0], cell[1])
        self._drag = None

    def mouseDoubleClickEvent(self, e) -> None:  # noqa: N802
        """Fit the view."""
        self.fit()

    # ----- painting

    def paintEvent(self, e) -> None:  # noqa: N802
        """Draw everything, map first."""
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.fillRect(self.rect(), QColor('#3a3a3a'))
        view = self.view_transform()
        a = self._arena
        now = self._clock()
        self._draw_map(p, view)
        self._draw_grid(p, view)
        self._draw_mission_nav_cells(p, view)
        self._draw_markers(p, view)
        self._draw_path(p, view)
        self._draw_hints(p, view, now)
        self._draw_tasks(p, view)
        self._draw_attention(p, view, now)
        self._draw_robot(p, view)
        self._draw_cell_texts(p, view)
        self._draw_overlay(p, now)
        if a.lidar_covered:
            p.setPen(QColor('#ff5252'))
            p.setFont(_font(14, bold=True))
            p.drawText(10, self.height() - 12, 'LIDAR COVERED')
        p.end()

    def _draw_map(self, p: QPainter, view: QTransform) -> None:
        m = self._arena.map
        if m is None:
            return
        base = self._arena.frames.get(m.frame)
        if base is None:
            return
        version, img = self._image_cache
        if version != m.version or img is None:
            data = m.image.copy(order='C')
            img = QImage(data.data, m.width, m.height, m.width,
                         QImage.Format_Grayscale8).copy()
            self._image_cache = (m.version, img)
        pose = compose(base, m.origin)
        local = QTransform()
        local.translate(pose[0], pose[1])
        local.rotateRadians(pose[2])
        p.save()
        p.setTransform(local * view)
        # Row 0 of the image is at the origin (y = 0); with +y up it is drawn at
        # the bottom, as it should be.
        p.drawImage(QRectF(0, 0, m.width * m.resolution, m.height * m.resolution), img)
        p.restore()

    def _draw_grid(self, p: QPainter, view: QTransform) -> None:
        pitch = self._arena.pitch
        x0, y1 = self.to_arena(0, 0)
        x1, y0 = self.to_arena(self.width(), self.height())
        i0, i1 = int(math.floor(x0 / pitch)) - 1, int(math.ceil(x1 / pitch)) + 1
        j0, j1 = int(math.floor(y0 / pitch)) - 1, int(math.ceil(y1 / pitch)) + 1
        if (i1 - i0) * (j1 - j0) > 4000:
            return
        p.save()
        p.setTransform(view)
        pen = QPen(QColor(90, 160, 255, 110))
        pen.setCosmetic(True)
        pen.setStyle(Qt.DashLine)
        p.setPen(pen)
        for i in range(i0, i1 + 1):
            x = (i + 0.5) * pitch
            p.drawLine(QPointF(x, j0 * pitch), QPointF(x, j1 * pitch))
        for j in range(j0, j1 + 1):
            y = (j + 0.5) * pitch
            p.drawLine(QPointF(i0 * pitch, y), QPointF(i1 * pitch, y))
        if self._selected:
            cx, cy = cell_centre(self._selected, pitch)
            sel = QPen(QColor('#00e5ff'))
            sel.setCosmetic(True)
            sel.setWidth(3)
            p.setPen(sel)
            p.setBrush(Qt.NoBrush)
            p.drawRect(QRectF(cx - pitch / 2, cy - pitch / 2, pitch, pitch))
        p.restore()
        # Cell indices, small, in screen space, only over the mapped area.
        bounds = self._map_bounds()
        if self._scale >= 40:
            p.setPen(QColor(150, 190, 255, 160))
            p.setFont(_font(7))
            for i in range(i0, i1 + 1):
                for j in range(j0, j1 + 1):
                    if bounds and not (bounds[0] <= i * pitch <= bounds[2]
                                       and bounds[1] <= j * pitch <= bounds[3]):
                        continue
                    pt = view.map(QPointF(i * pitch - pitch / 2 + 0.03,
                                          j * pitch + pitch / 2 - 0.03))
                    p.drawText(QPointF(pt.x() + 1, pt.y() + 9), f'{i},{j}')

    def _draw_mission_nav_cells(self, p: QPainter, view: QTransform) -> None:
        a = self._arena
        pitch = a.pitch
        p.save()
        p.setTransform(view)
        # Cells mission_nav keeps out of: stairs solid, terrain hatched.
        for cells, colour, pattern in (
                (a.stairs_cells, QColor(109, 76, 65, 120), Qt.SolidPattern),
                (a.terrain_cells, QColor(239, 108, 0, 160), Qt.BDiagPattern)):
            p.setPen(Qt.NoPen)
            p.setBrush(QBrush(colour, pattern))
            for c in cells:
                cx, cy = cell_centre(c, pitch)
                p.drawRect(QRectF(cx - pitch / 2, cy - pitch / 2, pitch, pitch))
        pen = QPen(QColor('#ce93d8'))
        pen.setWidthF(0.06)
        p.setPen(pen)
        for c1, c2 in a.curtain_sides:
            seg = side_segment(c1, c2, pitch)
            if seg:
                p.drawLine(QPointF(seg[0], seg[1]), QPointF(seg[2], seg[3]))
        if a.final_boundary:
            near, far, x, y = a.final_boundary
            cx, cy = cell_centre(near, pitch)
            pen = QPen(QColor('#ff1744'))
            pen.setWidthF(0.05)
            p.setPen(pen)
            p.setBrush(Qt.NoBrush)
            p.drawRect(QRectF(cx - pitch / 2 + 0.05, cy - pitch / 2 + 0.05,
                              pitch - 0.1, pitch - 0.1))
            p.setBrush(QColor('#ff1744'))
            p.drawEllipse(QPointF(x, y), 0.06, 0.06)
        p.restore()

    def _draw_markers(self, p: QPainter, view: QTransform) -> None:
        for m in self._arena.markers:
            base = self._arena.frames.get(m.frame)
            if base is None:
                continue
            self._draw_marker(p, view, compose(base, m.pose), m)

    def _draw_marker(self, p: QPainter, view: QTransform, pose, m: Marker2D) -> None:
        p.save()
        p.setTransform(view)
        colour = _qc(m.color, 0.7)
        if m.type in (M_CUBE_LIST, M_SPHERE_LIST, M_POINTS):
            sx, sy = max(m.scale[0], 0.02), max(m.scale[1], 0.02)
            p.setPen(Qt.NoPen)
            for k, (x, y) in enumerate(m.points):
                c = _qc(m.colors[k], 0.45) if k < len(m.colors) else _qc(m.color, 0.45)
                p.setBrush(c)
                wx, wy = apply(pose, x, y)
                rect = QRectF(wx - sx / 2, wy - sy / 2, sx, sy)
                if m.type == M_CUBE_LIST:
                    p.drawRect(rect)
                else:
                    p.drawEllipse(rect)
        elif m.type in (M_LINE_LIST, M_LINE_STRIP):
            pen = QPen(colour)
            pen.setWidthF(max(m.scale[0], 0.01))
            p.setPen(pen)
            pts = [QPointF(*apply(pose, x, y)) for x, y in m.points]
            if m.type == M_LINE_STRIP:
                for k in range(len(pts) - 1):
                    p.drawLine(pts[k], pts[k + 1])
            else:
                for k in range(0, len(pts) - 1, 2):
                    p.drawLine(pts[k], pts[k + 1])
        elif m.type in (M_CUBE, M_SPHERE, M_CYLINDER):
            p.setPen(Qt.NoPen)
            p.setBrush(colour)
            sx, sy = max(m.scale[0], 0.02), max(m.scale[1], 0.02)
            rect = QRectF(pose[0] - sx / 2, pose[1] - sy / 2, sx, sy)
            if m.type == M_CUBE:
                p.drawRect(rect)
            else:
                p.drawEllipse(rect)
        elif m.type == M_TEXT and m.text:
            p.restore()
            pt = view.map(QPointF(pose[0], pose[1]))
            _label(p, pt.x() - 3 * len(m.text), pt.y() - 18, m.text, _qc(m.color), size=9)
            return
        p.restore()

    def _draw_path(self, p: QPainter, view: QTransform) -> None:
        a = self._arena
        base = a.frames.get(a.path_frame)
        if base is None or len(a.path) < 2:
            return
        path = QPainterPath()
        pts = [apply(base, x, y) for x, y in a.path]
        path.moveTo(*pts[0])
        for x, y in pts[1:]:
            path.lineTo(x, y)
        p.save()
        p.setTransform(view)
        pen = QPen(QColor('#76ff03'))
        pen.setCosmetic(True)
        pen.setWidth(2)
        p.setPen(pen)
        p.setBrush(Qt.NoBrush)
        p.drawPath(path)
        p.restore()

    def _draw_hints(self, p: QPainter, view: QTransform, now: float) -> None:
        pitch = self._arena.pitch
        for h in self._arena.hints:
            fresh = (now - h.received_at) <= self._fade_s
            colour = QColor(HINT_COLOURS.get(h.kind, '#9e9e9e'))
            colour.setAlphaF(0.9 if fresh else 0.35)
            shape = hint_shape(h, pitch)
            p.save()
            p.setTransform(view)
            if shape[0] == 'edge':
                pen = QPen(colour)
                pen.setWidthF(0.10)
                p.setPen(pen)
                p.drawLine(QPointF(shape[1], shape[2]), QPointF(shape[3], shape[4]))
                anchor = ((shape[1] + shape[3]) / 2, (shape[2] + shape[4]) / 2)
            elif shape[0] == 'cell':
                p.setPen(QPen(colour, 0))
                p.setBrush(QBrush(colour, Qt.FDiagPattern))
                s = pitch * 0.9
                p.drawRect(QRectF(shape[1] - s / 2, shape[2] - s / 2, s, s))
                anchor = (shape[1], shape[2])
            elif shape[0] == 'tape':
                pen = QPen(colour)
                pen.setWidthF(0.08)
                p.setPen(pen)
                p.drawLine(QPointF(shape[3], shape[4]), QPointF(shape[5], shape[6]))
                anchor = (shape[1], shape[2])
            else:
                p.setBrush(colour)
                p.setPen(Qt.NoPen)
                p.drawEllipse(QPointF(shape[1], shape[2]), 0.08, 0.08)
                anchor = (shape[1], shape[2])
            p.restore()
            pt = view.map(QPointF(*anchor))
            _label(p, pt.x() + 4, pt.y() + 2, f'{h.kind_name} #{h.hint_id} {h.confidence:.2f}',
                   QColor(255, 255, 255, 255 if fresh else 140))

    def _draw_tasks(self, p: QPainter, view: QTransform) -> None:
        pitch = self._arena.pitch
        by_cell = {}
        for t in self._run.tasks:
            if t.cell is not None:
                by_cell.setdefault(t.cell, []).append(t)
        for cell, tasks in by_cell.items():
            cx, cy = cell_centre(cell, pitch)
            for k, t in enumerate(tasks):
                pt = view.map(QPointF(cx - pitch * 0.4, cy - pitch * 0.25))
                rect = QRectF(pt.x() + 30 * k, pt.y(), 28, 16)
                p.setPen(Qt.NoPen)
                p.setBrush(QColor(TASK_COLOURS.get(t.status_name, '#424242')))
                p.drawRoundedRect(rect, 3, 3)
                p.setPen(QColor('white'))
                p.setFont(_font(8, bold=True))
                p.drawText(rect, Qt.AlignCenter, t.task_id)

    def _draw_attention(self, p: QPainter, view: QTransform, now: float) -> None:
        pitch = self._arena.pitch
        for a in self._arena.attention:
            p.save()
            p.setTransform(view)
            pen = QPen(QColor('#ffeb3b'))
            pen.setCosmetic(True)
            pen.setWidth(2)
            pen.setStyle(Qt.DotLine)
            p.setPen(pen)
            p.setBrush(Qt.NoBrush)
            anchor = None
            if a.target:
                cx, cy = cell_centre(a.target, pitch)
                p.drawEllipse(QPointF(cx, cy), pitch * 0.42, pitch * 0.42)
                anchor = (cx, cy + pitch * 0.42)
            if a.point:
                p.drawLine(QPointF(a.point[0] - 0.1, a.point[1]),
                           QPointF(a.point[0] + 0.1, a.point[1]))
                p.drawLine(QPointF(a.point[0], a.point[1] - 0.1),
                           QPointF(a.point[0], a.point[1] + 0.1))
                anchor = anchor or a.point
            p.restore()
            if anchor:
                pt = view.map(QPointF(*anchor))
                _label(p, pt.x() - 40, pt.y() + 2,
                       f'{a.type_name} #{a.request_id} {max(0, a.expires_at - now):.0f}s',
                       QColor('#ffeb3b'))

    def _draw_robot(self, p: QPainter, view: QTransform) -> None:
        a = self._arena
        p.save()
        p.setTransform(view)
        if len(a.trail) > 1:
            pen = QPen(QColor(0, 229, 255, 150))
            pen.setCosmetic(True)
            pen.setWidth(2)
            p.setPen(pen)
            p.setBrush(Qt.NoBrush)
            path = QPainterPath()
            path.moveTo(*a.trail[0])
            for x, y in a.trail[1:]:
                path.lineTo(x, y)
            p.drawPath(path)
        if a.robot:
            x, y, t = a.robot
            body = QPolygonF([QPointF(*apply(a.robot, dx, dy)) for dx, dy in (
                (0.33, 0.0), (-0.25, 0.2), (-0.25, -0.2))])
            p.setPen(QPen(QColor('black'), 0))
            stale = self._clock() - a.robot_at > 2.0
            p.setBrush(QColor('#9e9e9e' if stale else '#00e5ff'))
            p.drawPolygon(body)
        p.restore()

    def _draw_cell_texts(self, p: QPainter, view: QTransform) -> None:
        pitch = self._arena.pitch
        for cell, text in self._arena.cell_texts.items():
            if text.strip() == '?':
                continue            # a queried cell with nothing known yet
            cx, cy = cell_centre(cell, pitch)
            pt = view.map(QPointF(cx - pitch * 0.45, cy + pitch * 0.45))
            _label(p, pt.x(), pt.y() + 2, text, QColor('#fff176'),
                   max_width=pitch * self._scale * 0.9)

    def _draw_overlay(self, p: QPainter, now: float) -> None:
        a = self._arena
        p.setFont(_font(9))
        p.setPen(QColor('white'))
        lines = []
        if a.robot:
            cell = cell_of(a.robot[0], a.robot[1], a.pitch)
            lines.append(f'robot ({a.robot[0]:.2f}, {a.robot[1]:.2f}) '
                         f'{math.degrees(a.robot[2]):.0f} deg, cell {cell}, '
                         f'tf {now - a.robot_at:.1f}s ago'
                         + (f' ({a.robot_frame})' if a.robot_frame else ''))
        else:
            lines.append('robot: no TF from arena to base_footprint or base_link')
        if a.map is None:
            lines.append('no /map yet')
        elif a.map.frame not in a.frames:
            lines.append(f'no TF arena -> {a.map.frame}: map not drawn')
        if self._hover:
            c = cell_of(self._hover[0], self._hover[1], a.pitch)
            lines.append(f'cursor ({self._hover[0]:.2f}, {self._hover[1]:.2f}) cell {c}')
        for k, line in enumerate(lines):
            p.drawText(10, 16 + 14 * k, line)
        legend = ('hints: curtain purple, stairs brown, terrain orange, slots teal, '
                  'tape red | tasks: green accepted, yellow pending, grey dry run | '
                  'yellow ring: attention')
        p.setPen(QColor(220, 220, 220))
        p.setFont(_font(8))
        p.drawText(QRectF(10, self.height() - 34, self.width() - 20, 16),
                   Qt.AlignRight, legend)


def _label(p: QPainter, x: float, y: float, text: str, colour: QColor,
           size: int = 8, max_width: float = 0.0) -> None:
    """Draw text with a dark backing so it reads on both free and unknown space."""
    p.setFont(_font(size))
    fm = p.fontMetrics()
    if max_width > 0:
        text = fm.elidedText(text, Qt.ElideRight, int(max_width))
    w, h = fm.horizontalAdvance(text) + 6, fm.height() + 2
    p.setPen(Qt.NoPen)
    p.setBrush(QColor(0, 0, 0, 160))
    p.drawRoundedRect(QRectF(x, y, w, h), 3, 3)
    p.setPen(colour)
    p.drawText(QRectF(x, y, w, h), Qt.AlignCenter, text)


def _font(size: int, bold: bool = False) -> QFont:
    f = QFont()
    f.setPointSize(size)
    f.setBold(bold)
    return f
