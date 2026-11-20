"""
Compose bag camera frames into one labelled video frame (tools/bag_video.py).

ROS-free. Panels are scaled to a common height and placed side by side, in
the given order, under a header with the bag time and the robot's pose, so
the owner can annotate a walk (truth.yaml, spec section 15).
"""

import math
from typing import Optional, Sequence, Tuple

import cv2
import numpy as np

HEADER_PX = 44


def yaw_deg(t: np.ndarray) -> float:
    """Heading of a 4 x 4 pose about z, degrees."""
    return math.degrees(math.atan2(t[1, 0], t[0, 0]))


def pose_label(t: Optional[np.ndarray], frame: str,
               cell_pitch_m: float) -> str:
    """'arena x 1.23 y -0.40 yaw 90 cell (1, 0)', or a 'no pose' note."""
    if t is None:
        return f'no {frame} pose'
    x, y = float(t[0, 3]), float(t[1, 3])
    text = f'{frame} x {x:5.2f} y {y:5.2f} yaw {yaw_deg(t):4.0f}'
    if cell_pitch_m > 0:
        text += (f'  cell ({round(x / cell_pitch_m)}, '
                 f'{round(y / cell_pitch_m)})')
    return text


def compose(panels: Sequence[Tuple[str, Optional[np.ndarray], float]],
            height: int, header: str) -> np.ndarray:
    """
    Return one BGR frame: a header line over the panels side by side.

    panels: (name, image or None, aspect). Each panel is height x
    round(height * aspect) whatever its image, so every frame of a video
    has the same size (video writers drop frames of another size). An image
    is fitted inside its panel with its own aspect; a missing one becomes a
    grey panel with its name.
    """
    tiles = []
    for name, img, aspect in panels:
        width = max(1, round(height * aspect))
        tile = np.full((height, width, 3), 60, np.uint8)
        if img is None:
            cv2.putText(tile, f'{name}: no image', (10, height // 2),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (200, 200, 200), 2)
        else:
            if img.ndim == 2:
                img = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
            scale = min(width / img.shape[1], height / img.shape[0])
            w = max(1, round(img.shape[1] * scale))
            h = max(1, round(img.shape[0] * scale))
            x0, y0 = (width - w) // 2, (height - h) // 2
            tile[y0:y0 + h, x0:x0 + w] = cv2.resize(
                img, (w, h), interpolation=cv2.INTER_AREA)
            for colour, thick in (((0, 0, 0), 4), ((255, 255, 255), 2)):
                cv2.putText(tile, name, (10, height - 12),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.7, colour, thick)
        tiles.append(tile)
    body = np.hstack(tiles)
    # Codecs need even dimensions.
    width = body.shape[1] + body.shape[1] % 2
    out = np.zeros((HEADER_PX + height + height % 2, width, 3), np.uint8)
    out[HEADER_PX:HEADER_PX + height, :body.shape[1]] = body
    cv2.putText(out, header, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8,
                (255, 255, 255), 2)
    return out


class PoseGuard:
    """
    Latches 'lost' once the pose moves faster than a walking robot can.

    SLAM can diverge mid-walk; after that the pose is meaningless, and an
    annotator must not copy coordinates from it.
    """

    def __init__(self, max_speed_mps: float = 2.0) -> None:
        """Set the speed above which the pose is taken as lost."""
        self.max_speed = max_speed_mps
        self.lost_at: Optional[float] = None
        self._last: Optional[Tuple[float, float, float]] = None

    def update(self, t: float, x: float, y: float) -> bool:
        """Record a pose at bag time t; return True while it is trusted."""
        if self.lost_at is not None:
            return False
        if self._last is not None:
            t0, x0, y0 = self._last
            dt = t - t0
            if dt > 0 and math.hypot(x - x0, y - y0) > self.max_speed * dt \
                    + 0.05:
                self.lost_at = t
                return False
        self._last = (t, x, y)
        return True
