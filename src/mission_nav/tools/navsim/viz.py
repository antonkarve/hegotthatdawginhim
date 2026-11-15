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
        'stairs': ('>', 'blue'), 'curtain': ('|', 'magenta'),
        'debris': ('v', 'sienna')}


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


PURPOSE_WORDS = {
    'frontier': 'explore: go to the chosen frontier',
    'inspect': 'cover: look into a cell the cameras missed',
    'request': 'detour: answer a perception request',
    'curtain': 'portal: line up at the curtain',
    'stairs': 'portal: go to the stairs line-up',
    'dla': 'finish: drive to the Drone Launch Area',
    'room': 'cover: turn inside a room',
    'visual': 'cover: bring the cameras close',
    'recovery': 'recover: back out to open space',
}


def _frontier_mask(m: np.ndarray) -> np.ndarray:
    from scipy import ndimage as ndi
    unk = m == -1
    nb = ndi.binary_dilation(unk, structure=[[0, 1, 0], [1, 1, 1], [0, 1, 0]])
    return (m == 0) & nb


def save_clip(mission, t0: float, t1: float, path: str, title: str,
              half_m: float = 2.6, fps: int = 5, event_window_s: float = 25.0):
    """Zoomed GIF of one part of a run, with frontiers, goal and captions.

    Needs a run with snapshot_every_s around 1 s.
    """
    a = mission.a
    log = mission.log
    frames: List[Image.Image] = []
    for snap in log.snapshots:
        t, m, pose, _ = snap
        if t < t0 or t > t1:
            continue
        i = min(int(np.searchsorted(log.t, t)), len(log.state) - 1)
        state = log.state[i]
        dec = [d for d in log.decisions if d[0] <= t]
        goal = dec[-1] if dec else None
        evs = [e for e in log.events if t - event_window_s <= e[0] <= t]
        fig = plt.figure(figsize=(6.4, 5.4))
        ax = fig.add_axes([0.02, 0.2, 0.96, 0.72])
        img = map_image(m)
        fr = _frontier_mask(m)
        img[fr] = (0.0, 0.75, 0.85)
        ext = (0, m.shape[1] * A.RES, 0, m.shape[0] * A.RES)
        ax.imshow(img, origin='lower', extent=ext)
        sx0, sy0, sx1, sy1 = a.stairs
        ax.add_patch(plt.Rectangle((sx0, sy0), sx1 - sx0, sy1 - sy0,
                                   fill=False, ec='royalblue', lw=1.5,
                                   ls='--'))
        ax.text((sx0 + sx1) / 2, sy1 + 0.08, 'stairs', color='royalblue',
                ha='center', fontsize=8)
        sev_col = {'mild': 'gold', 'moderate': 'darkorange', 'severe': 'red'}
        for (tx0, ty0, tx1, ty1), sev in a.terrains:
            ax.add_patch(plt.Rectangle((tx0, ty0), tx1 - tx0, ty1 - ty0,
                                       fill=True, fc=sev_col[sev], alpha=0.18,
                                       ec=sev_col[sev], lw=1))
            ax.text((tx0 + tx1) / 2, (ty0 + ty1) / 2, sev, ha='center',
                    va='center', fontsize=7, color=sev_col[sev])
        if getattr(mission.p, 'tof_enabled', False):
            from matplotlib.patches import Wedge
            import world as W
            x_, y_, yaw_ = pose
            ax.add_patch(Wedge((x_, y_), W.TOF_FAR_M,
                               np.degrees(yaw_ - W.TOF_HALF_FOV),
                               np.degrees(yaw_ + W.TOF_HALF_FOV),
                               width=W.TOF_FAR_M - W.TOF_NEAR_M,
                               fc='mediumpurple', alpha=0.25, ec='none'))
        for o in a.objects:
            mk, col = MARK[o.kind]
            seen = mission.per.first_seen.get(o.oid, 1e9) <= t
            ax.plot(o.x, o.y, mk, color=col, ms=9,
                    mfc=col if seen else 'none', mew=1.5)
        poses = np.array(log.pose[:i + 1])
        if len(poses):
            ax.plot(poses[:, 0], poses[:, 1], '-', color='tab:orange', lw=1.2)
        if goal is not None:
            ax.plot(*goal[2], marker='*', color='crimson', ms=16, mec='white')
        x, y, yaw = pose
        ax.plot(x, y, 'o', color='tab:orange', ms=9)
        ax.arrow(x, y, 0.35 * np.cos(yaw), 0.35 * np.sin(yaw), width=0.03,
                 color='tab:orange')
        ax.set_xlim(x - half_m, x + half_m)
        ax.set_ylim(y - half_m * 0.75, y + half_m * 0.75)
        ax.set_xticks([])
        ax.set_yticks([])
        fig.text(0.02, 0.955, f'{title}   t = {t:.0f} s   state {state}',
                 fontsize=10, weight='bold')
        words = PURPOSE_WORDS.get(goal[1], goal[1]) if goal else 'deciding'
        note = f' ({goal[3]})' if goal and goal[3] else ''
        if state == 'ON_STAIRS':
            words, note = 'portal: crossing the stairs, SLAM paused (map frozen)', ''
        elif state == 'PUSHING_CURTAIN':
            words, note = 'portal: pushing through the curtain', ''
        fig.text(0.02, 0.145, f'Objective: {words}{note}', fontsize=9.5)
        for k, e in enumerate(evs[-3:]):
            fig.text(0.02, 0.10 - 0.04 * k, f'{e[0]:.0f} s  {e[1]}',
                     fontsize=9, color='dimgray')
        fig.text(0.58, 0.145, 'cyan frontier  * goal  purple ToF  v debris',
                 fontsize=8.5, color='dimgray')
        fig.canvas.draw()
        w, h = fig.canvas.get_width_height()
        buf = np.frombuffer(fig.canvas.tostring_rgb(), np.uint8)
        frames.append(Image.fromarray(buf.reshape(h, w, 3)))
        plt.close(fig)
    if frames:
        frames[0].save(path, save_all=True, append_images=frames[1:],
                       duration=int(1000 / fps), loop=0, optimize=True)
    return len(frames)
