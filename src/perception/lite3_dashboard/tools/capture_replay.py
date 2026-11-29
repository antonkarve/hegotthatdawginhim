#!/usr/bin/env python3
"""
Capture the dashboard during a bag replay: an H.264 video and PNG stills.

Runs the real dashboard window offscreen (no display needed) with a local
command target, grabs it at --fps wall-clock frames per second, and steps
through the tabs and the camera views on a schedule in bag seconds (from
/clock). Stops after FINISHING has been shown for --tail seconds, or at
--max-s wall seconds. The ssh-driven status fields show offline: there is
no robot to poll.

Usage (workspace sourced, replay started separately on the same domain):
  python3 tools/capture_replay.py OUT_DIR [--fps 10] [--max-s 420]
"""

import argparse
import os
import sys
import time

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')

import cv2  # noqa: E402
import numpy as np  # noqa: E402
from python_qt_binding.QtCore import QTimer  # noqa: E402
from python_qt_binding.QtGui import QImage  # noqa: E402
from python_qt_binding.QtWidgets import QApplication  # noqa: E402
from rclpy.qos import qos_profile_sensor_data  # noqa: E402
from lite3_interfaces.msg import MissionState  # noqa: E402
from rosgraph_msgs.msg import Clock  # noqa: E402

from lite3_dashboard.app import (  # noqa: E402
    arena_yaml, default_config, load_config)
from lite3_dashboard.core.arena import ArenaState, load_pitch  # noqa: E402
from lite3_dashboard.core.commands import HostEnv, load_commands  # noqa: E402
from lite3_dashboard.core.media import (  # noqa: E402
    CameraFeed, ScenesAndQr, SurvivorLog, TopicStats)
from lite3_dashboard.core.model import RunModel  # noqa: E402
from lite3_dashboard.core.ssh import LocalTarget  # noqa: E402

SIZE = (1920, 1080)

# (bag seconds, tab title, camera or None to keep). Walk B: scenes resolve
# from about 20 s, terrain at 169 s, curtain at 195 s, stairs at 215 s.
SCHEDULE = (
    (0, 'Tasks', 'front'),
    (30, 'Hints / attention', None),
    (55, 'Scenes', 'left'),
    (80, 'QR', None),
    (100, 'Survivors', 'right'),
    (120, 'Tasks', 'front'),
    (150, 'Alerts / log', None),
    (165, 'Hints / attention', None),
    (200, 'Scenes', 'left'),
    (225, 'Health', None),
    (240, 'Tasks', 'front'),
)


def qimage_bgr(img: QImage) -> np.ndarray:
    """Convert a grabbed QImage to a BGR array."""
    img = img.convertToFormat(QImage.Format_RGB32)
    w, h = img.width(), img.height()
    ptr = img.bits()
    ptr.setsize(h * img.bytesPerLine())
    arr = np.frombuffer(ptr, np.uint8).reshape(h, img.bytesPerLine() // 4, 4)
    return arr[:, :w, :3].copy()


def main() -> int:
    """Run the capture; exit 0 when the video is written."""
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    ap.add_argument('out')
    ap.add_argument('--fps', type=float, default=10.0)
    ap.add_argument('--max-s', type=float, default=420.0)
    ap.add_argument('--tail', type=float, default=8.0)
    ap.add_argument('--view', type=float, nargs=4,
                    default=[-0.8, -1.4, 5.8, 3.1],
                    help='map view in arena metres: x0 y0 x1 y1')
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)

    cfg = load_config(default_config())
    cfg['log_dir'] = args.out
    app = QApplication(sys.argv[:1])
    model = RunModel(300)
    arena = ArenaState(load_pitch(arena_yaml(), 1.02))
    feed, stats = CameraFeed(), TopicStats()
    scenes = ScenesAndQr(10, 200, cfg.get('qr', {}).get('stray_texts', []))
    survivors = SurvivorLog(['survivor', 'printed_person'], 300)

    import rclpy
    from lite3_dashboard.ros_bridge import RosThread
    from lite3_dashboard.ui.main_window import MainWindow
    ros = RosThread(model, cfg['topics'], 30, arena, cfg.get('frames', {}),
                    0.2, feed=feed, scenes=scenes, stats=stats,
                    survivors=survivors,
                    camera_topic=cfg['camera']['topic'],
                    camera_topics=cfg['camera'].get('topics', {}))
    clock = {'t0': None, 't': 0.0}

    def on_clock(m):
        t = m.clock.sec + m.clock.nanosec * 1e-9
        if clock['t0'] is None:
            clock['t0'] = t
        clock['t'] = t - clock['t0']

    cnode = rclpy.create_node('dashboard_capture_clock')
    cnode.create_subscription(Clock, '/clock', on_clock,
                              qos_profile_sensor_data)
    ros._executor.add_node(cnode)
    ros.start()

    ws = os.path.expanduser('~/hegotthatdawginhim')
    env = HostEnv(ws, int(os.environ.get('ROS_DOMAIN_ID', '42')))
    win = MainWindow(cfg, load_commands(cfg['commands']), env,
                     LocalTarget().argv, model, 'bag replay (walk B)',
                     arena=arena, feed=feed, scenes=scenes, stats=stats,
                     local_env=env, context={},
                     local_argv_fn=LocalTarget().argv,
                     survivors=survivors)
    win.resize(*SIZE)
    win.show()

    def hold_view() -> None:
        # The arena, not the whole SLAM map: Fit also takes in far-off
        # attention targets from noisy placements.
        m = win._map
        x0, y0, x1, y1 = args.view
        m._follow = False
        m._fitted = True
        m._centre = ((x0 + x1) / 2.0, (y0 + y1) / 2.0)
        m._scale = min(max(m.width(), 100) / (x1 - x0),
                       max(m.height(), 100) / (y1 - y0))
        m.update()

    tabs = {win._tabs.tabText(i): i for i in range(win._tabs.count())}
    buttons = {b.text(): b for b in win._camera._group.buttons()}
    state = {'step': -1, 'finish_at': None, 'frames': 0, 'stills': set(),
             'writer': None, 'size': None}
    t_start = time.time()

    def apply(step: int) -> None:
        _, tab, cam = SCHEDULE[step]
        if tab in tabs:
            win._tabs.setCurrentIndex(tabs[tab])
        if cam and cam in buttons:
            buttons[cam].setChecked(True)

    def tick() -> None:
        t = clock['t'] if clock['t0'] is not None else 0.0
        nxt = state['step'] + 1
        while nxt < len(SCHEDULE) and t >= SCHEDULE[nxt][0]:
            state['step'] = nxt
            apply(nxt)
            nxt += 1
        hold_view()
        win._refresh()
        app.processEvents()
        frame = qimage_bgr(win.grab().toImage())
        if state['writer'] is None:
            # The window may grow past SIZE to fit its minimum size; record
            # it as it is (even dimensions for H.264).
            h, w = frame.shape[:2]
            state['size'] = (w - w % 2, h - h % 2)
            state['writer'] = cv2.VideoWriter(
                os.path.join(args.out, 'dashboard_walkB.mp4'),
                cv2.VideoWriter_fourcc(*'avc1'), args.fps, state['size'])
        writer = state['writer']
        w, h = state['size']
        if frame.shape[1] < w or frame.shape[0] < h:
            frame = cv2.copyMakeBorder(
                frame, 0, max(0, h - frame.shape[0]), 0,
                max(0, w - frame.shape[1]), cv2.BORDER_CONSTANT)
        frame = frame[:h, :w]
        # Write as many copies as wall time asks for, so the video plays
        # in real time even when a grab takes longer than a frame period.
        due = int((time.time() - t_start) * args.fps) + 1
        while state['frames'] < due:
            writer.write(frame)
            state['frames'] += 1
        mark = int(t // 15) * 15
        if clock['t0'] is not None and t >= 0 and \
                mark not in state['stills']:
            state['stills'].add(mark)
            cv2.imwrite(os.path.join(args.out, f'still_{mark:03d}s.png'),
                        frame)
        snap = model.snapshot()
        if state['finish_at'] is None and \
                snap.mission_state == MissionState.STATE_FINISHING:
            state['finish_at'] = time.time()
        done = state['finish_at'] is not None and \
            time.time() - state['finish_at'] > args.tail
        if done or time.time() - t_start > args.max_s:
            for title in ('Tasks', 'Scenes', 'Hints / attention', 'QR'):
                if title in tabs:
                    win._tabs.setCurrentIndex(tabs[title])
                    win._refresh()
                    app.processEvents()
                    name = title.split()[0].lower()
                    win.grab().save(os.path.join(args.out,
                                                 f'final_{name}.png'))
            writer.release()
            app.quit()

    timer = QTimer()
    timer.timeout.connect(tick)
    timer.start(int(1000 / args.fps))
    app.exec_()
    ros.stop()
    print(f'dashboard capture: {state["frames"]} frames in {args.out}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
