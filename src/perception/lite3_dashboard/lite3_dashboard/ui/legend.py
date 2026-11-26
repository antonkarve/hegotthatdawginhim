"""
The map legend: what each colour and shape on the arena map means.

Shown from the "Legend" drop-down above the map. The colours match
map_view.py; the exploration colours match mission_nav's exploration_node.
"""

from typing import Sequence, Tuple

from python_qt_binding.QtCore import QPointF, QRectF, Qt
from python_qt_binding.QtGui import QBrush, QColor, QFont, QPainter, QPen, QPixmap, QPolygonF
from python_qt_binding.QtWidgets import QGridLayout, QLabel, QWidget

from .map_view import HINT_COLOURS, TASK_COLOURS

# (section title, [(swatch kind, colour, text)])
LEGEND: Sequence[Tuple[str, Sequence[Tuple[str, str, str]]]] = (
    ('SLAM map (/map)', (
        ('fill', '#ffffff', 'free space'),
        ('fill', '#000000', 'wall or obstacle'),
        ('fill', '#c8c8c8', 'not seen yet'),
        ('dash', '#5aa0ff', 'cell boundaries (1.02 m); small numbers: cell i,j'),
        ('outline', '#00e5ff', 'selected cell (details in the Cell tab)'),
    )),
    ('Robot', (
        ('tri', '#00e5ff', 'robot, pointing forward'),
        ('tri', '#9e9e9e', 'robot, position over 2 s old'),
        ('line', '#00e5ff', 'trail'),
        ('line', '#76ff03', 'Nav2 planned path'),
    )),
    ('Perception hints (label: kind #id confidence; faded: not seen for 2 s)', (
        ('line', HINT_COLOURS[1], 'curtain, on the cell side'),
        ('hatch', HINT_COLOURS[2], 'stairs'),
        ('hatch', HINT_COLOURS[3], 'uneven terrain'),
        ('hatch', HINT_COLOURS[4], 'slots'),
        ('line', HINT_COLOURS[5], 'final-cell tape'),
    )),
    ('What mission_nav took from the hints', (
        ('fill', '#6d4c41', 'stairs cell: Nav2 keeps out, crossed by script'),
        ('bdiag', '#ef6c00', 'terrain cell: Nav2 keeps out, crossed in high step'),
        ('line', '#ce93d8', 'curtain side it may push through'),
        ('outline', '#ff1744', 'final cell (red dot: tape point)'),
    )),
    ('Exploration (mission_nav markers)', (
        ('fill', '#19cc19', 'cell reached'),
        ('fill', '#e6cc19', 'cell still to visit'),
        ('fill', '#e61919', 'cell blocked or without a goal'),
        ('line', '#194ce6', 'virtual wall across the arena opening (red: suspected)'),
    )),
    ('Tasks (badge M01-M05 at the reported cell)', (
        ('badge', TASK_COLOURS['ACCEPTED'], 'accepted by the scoring server'),
        ('badge', TASK_COLOURS['PENDING'], 'pending (queued or being sent)'),
        ('badge', TASK_COLOURS['FAILING'], 'failing (timeouts, retrying)'),
        ('badge', TASK_COLOURS['REJECTED'], 'rejected or invalid'),
        ('badge', TASK_COLOURS['DRY_RUN'], 'dry run (logged, not sent)'),
    )),
    ('Other', (
        ('ring', '#ffeb3b', 'attention request: perception asks to look again '
                            '(seconds to expiry)'),
        ('label', '#fff176', 'scene label: scene [items] Sn (n: survivor votes)'),
        ('text', '#ff5252', 'LIDAR COVERED: mission_nav sees nothing ahead'),
    )),
)


def swatch(kind: str, colour: str, size: int = 22) -> QPixmap:
    """Draw one legend swatch."""
    pix = QPixmap(size, size)
    pix.fill(QColor('#3a3a3a'))
    p = QPainter(pix)
    p.setRenderHint(QPainter.Antialiasing)
    c = QColor(colour)
    r = QRectF(3, 3, size - 6, size - 6)
    if kind == 'fill':
        p.setPen(QPen(QColor('#888888'), 1))
        p.setBrush(c)
        p.drawRect(r)
    elif kind in ('hatch', 'bdiag'):
        p.setPen(QPen(c, 1))
        p.setBrush(QBrush(c, Qt.FDiagPattern if kind == 'hatch' else Qt.BDiagPattern))
        p.drawRect(r)
    elif kind == 'outline':
        p.setPen(QPen(c, 2))
        p.setBrush(Qt.NoBrush)
        p.drawRect(r)
    elif kind in ('line', 'dash'):
        pen = QPen(c, 3 if kind == 'line' else 1)
        if kind == 'dash':
            pen.setStyle(Qt.DashLine)
        p.setPen(pen)
        p.drawLine(QPointF(2, size / 2), QPointF(size - 2, size / 2))
    elif kind == 'tri':
        p.setPen(QPen(QColor('black'), 1))
        p.setBrush(c)
        p.drawPolygon(QPolygonF([QPointF(size - 3, size / 2), QPointF(4, 4),
                                 QPointF(4, size - 4)]))
    elif kind == 'ring':
        pen = QPen(c, 2)
        pen.setStyle(Qt.DotLine)
        p.setPen(pen)
        p.setBrush(Qt.NoBrush)
        p.drawEllipse(r)
    elif kind == 'badge':
        p.setPen(Qt.NoPen)
        p.setBrush(c)
        p.drawRoundedRect(QRectF(1, 5, size - 2, size - 10), 3, 3)
    elif kind in ('label', 'text'):
        p.setPen(Qt.NoPen)
        p.setBrush(QColor(0, 0, 0, 200))
        p.drawRoundedRect(QRectF(1, 5, size - 2, size - 10), 3, 3)
        p.setPen(c)
        f = QFont()
        f.setPointSize(7)
        f.setBold(True)
        p.setFont(f)
        p.drawText(QRectF(1, 5, size - 2, size - 10), Qt.AlignCenter, 'Ab')
    p.end()
    return pix


class LegendWidget(QWidget):
    """The whole legend, in two columns of sections."""

    def __init__(self) -> None:
        """Build the legend from LEGEND."""
        super().__init__()
        grid = QGridLayout(self)
        grid.setContentsMargins(10, 8, 10, 8)
        grid.setHorizontalSpacing(6)
        grid.setVerticalSpacing(2)
        half = (len(LEGEND) + 1) // 2
        rows = [0, 0]
        for k, (title, entries) in enumerate(LEGEND):
            col = 0 if k < half else 1
            base = col * 3
            t = QLabel(title)
            f = t.font()
            f.setBold(True)
            t.setFont(f)
            grid.addWidget(t, rows[col], base, 1, 2)
            rows[col] += 1
            for kind, colour, text in entries:
                sw = QLabel()
                sw.setPixmap(swatch(kind, colour))
                grid.addWidget(sw, rows[col], base)
                grid.addWidget(QLabel(text), rows[col], base + 1)
                rows[col] += 1
            grid.setRowMinimumHeight(rows[col], 8)     # space between sections
            rows[col] += 1
        # Swatch columns stay swatch-wide; titles spanning two columns widen
        # the text columns only.
        for base in (0, 3):
            grid.setColumnStretch(base, 0)
            grid.setColumnStretch(base + 1, 1)
        grid.setColumnMinimumWidth(2, 24)
