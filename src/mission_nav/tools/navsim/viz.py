"""Plots and animations for navsim runs."""

from typing import List, Optional

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from PIL import Image  # noqa: E402

import arena as A  # noqa: E402

MARK = {'survivor': ('*', 'red'), 'qr': ('s', 'black'),
        'hazard': ('^', 'gold'), 'prop': ('o', 'green'),
        'dla': ('D', 'blue'), 'terrain': ('x', 'cyan'),
        'stairs': ('>', 'blue'), 'curtain': ('|', 'magenta')}


def map_image(m: np.ndarray, labels: Optional[np.ndarray] = None,
              alpha: float = 0.45) -> np.ndarray:
    """RGB image of an occupancy map with optional room colours."""
    img = np.full(m.shape + (3,), 0.75)
    img[m == 0] = 1.0
    if labels is not None:
        cm = plt.cm.tab20
        for i in np.unique(labels):
            if i > 0:
                sel = (labels == i) & (m == 0)
                img[sel] = (1 - alpha) + alpha * np.array(cm(i % 20)[:3])
    img[m == 100] = 0.0
    return img


def draw_run(ax, mission, upto: Optional[int] = None, title: str = '',
             snap=None, show_truth=True):
    """Draw a run (or a snapshot) on an axis."""
    a = mission.a
    ext = (0, a.grid.shape[1] * A.RES, 0, a.grid.shape[0] * A.RES)
    if snap is not None:
        t, m, pose, labels = snap
    else:
        m, labels, pose = mission.mapper.map, mission.labels, \
            (mission.x, mission.y, mission.yaw)
        t = mission.t
    ax.imshow(map_image(m, labels), origin='lower', extent=ext)
    if show_truth:
        for o in a.objects:
            mk, col = MARK[o.kind]
            seen = o.oid in mission.per.seen_ids
            ax.plot(o.x, o.y, mk, color=col, ms=8, mfc=col if seen else 'none',
                    mew=1.5)
    poses = np.array(mission.log.pose)
    if len(poses):
        n = len(poses) if upto is None else upto
        n = int(np.searchsorted(mission.log.t, t)) + 1 if snap else n
        ax.plot(poses[:n, 0], poses[:n, 1], '-', color='tab:orange', lw=1.2)
    for x, y in mission.log.turns:
        ax.add_patch(plt.Circle((x, y), 0.25, fill=False, color='purple',
                                lw=1.5))
    x, y, yaw = pose
    ax.plot(x, y, 'o', color='tab:orange', ms=7)
    ax.arrow(x, y, 0.5 * np.cos(yaw), 0.5 * np.sin(yaw), width=0.04,
             color='tab:orange')
    for c in mission.stairs_cands:
        ax.plot(c[0], c[1], 'P', color='navy', ms=9)
    ax.set_title(title or f't = {t:.0f} s', fontsize=9)
    ax.set_xticks([])
    ax.set_yticks([])


def save_run(mission, path: str, title: str = ''):
    """Final-state figure."""
    fig, ax = plt.subplots(figsize=(8, 6))
    draw_run(ax, mission, title=title)
    fig.tight_layout()
    fig.savefig(path, dpi=90)
    plt.close(fig)


def save_gif(mission, path: str, title: str = '', every: int = 1,
             fps: int = 6):
    """Animated GIF from the run's snapshots."""
    frames: List[Image.Image] = []
    for i, snap in enumerate(mission.log.snapshots[::every]):
        fig, ax = plt.subplots(figsize=(6.4, 4.8))
        state = mission.log.state[min(int(np.searchsorted(
            mission.log.t, snap[0])), len(mission.log.state) - 1)]
        draw_run(ax, mission, snap=snap,
                 title=f'{title}  t={snap[0]:.0f} s  {state}')
        fig.tight_layout()
        fig.canvas.draw()
        w, h = fig.canvas.get_width_height()
        buf = np.frombuffer(fig.canvas.tostring_rgb(), np.uint8)
        frames.append(Image.fromarray(buf.reshape(h, w, 3)))
        plt.close(fig)
    if frames:
        frames[0].save(path, save_all=True, append_images=frames[1:],
                       duration=int(1000 / fps), loop=0, optimize=True)
