"""
Entry point: ros2 run lite3_dashboard dashboard [--config FILE] [--local WS] [--no-ros].

--local WS runs every command in a local bash in workspace WS instead of over
ssh (to try the UI without the robot). --no-ros skips the ROS subscriptions.
"""

import argparse
import os
import signal
import sys
from typing import List, Optional

import yaml

from .core.arena import ArenaState, load_pitch
from .core.commands import HostEnv, load_commands
from .core.media import CameraFeed, ScenesAndQr, SurvivorLog, TopicStats
from .core.model import RunModel
from .core.ssh import LocalTarget, SshTarget


def default_config() -> str:
    """Return the installed config/dashboard.yaml."""
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory('lite3_dashboard'),
                        'config', 'dashboard.yaml')


def arena_yaml() -> str:
    """Return lite3_bringup's config/arena.yaml, or '' if not installed."""
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory('lite3_bringup'),
                            'config', 'arena.yaml')
    except (ImportError, LookupError):
        return ''


def share_file(name: str) -> str:
    """Return a file in this package's installed config folder."""
    return os.path.join(os.path.dirname(default_config()), name)


def load_config(path: str) -> dict:
    """Read the YAML config."""
    with open(path, encoding='utf-8') as f:
        return yaml.safe_load(f)


def main(argv: Optional[List[str]] = None) -> int:
    """Start the dashboard."""
    ap = argparse.ArgumentParser(description='Lite 3 operator dashboard')
    ap.add_argument('--config', default=None)
    ap.add_argument('--local', metavar='WS', default=None,
                    help='run commands in a local bash in this workspace')
    ap.add_argument('--no-ros', action='store_true')
    args, _ = ap.parse_known_args(argv)

    cfg = load_config(args.config or default_config())
    host = cfg['hosts']['nuc']
    commands = load_commands(cfg['commands'])
    if args.local:
        target = LocalTarget()
        env = HostEnv(os.path.abspath(args.local), int(host['ros_domain_id']))
        name = f'LOCAL {args.local}'
    else:
        s = cfg.get('ssh', {})
        target = SshTarget(
            user=host['user'], address=host['address'],
            control_path=s.get('control_path', '~/.ssh/cm-%r@%h:%p'),
            control_persist_s=int(s.get('control_persist_s', 120)),
            connect_timeout_s=int(s.get('connect_timeout_s', 5)),
            server_alive_interval_s=int(s.get('server_alive_interval_s', 5)),
            server_alive_count_max=int(s.get('server_alive_count_max', 3)))
        env = HostEnv(host['workspace'], int(host['ros_domain_id']),
                      float(host.get('alias_timeout_s', 15.0)),
                      float(host.get('alias_kill_after_s', 3.0)))
        name = target.destination

    from python_qt_binding.QtWidgets import QApplication
    from .ui.main_window import MainWindow

    app = QApplication(sys.argv[:1])
    model = RunModel(int(cfg.get('ui', {}).get('alerts_max', 300)))
    mcfg = cfg.get('map', {})
    arena = ArenaState(
        pitch=load_pitch(arena_yaml(), float(mcfg.get('cell_pitch_fallback_m', 1.02))),
        trail_max=int(mcfg.get('trail_max_points', 600)),
        trail_min_step_m=float(mcfg.get('trail_min_step_m', 0.05)),
        per_cell_max=int(mcfg.get('per_cell_max', 20)))
    feed = CameraFeed()
    scenes = ScenesAndQr(int(cfg.get('scenes', {}).get('keep_queries', 10)),
                         int(cfg.get('qr', {}).get('keep', 200)),
                         cfg.get('qr', {}).get('stray_texts', []))
    stats = TopicStats()
    scfg = cfg.get('survivors', {})
    survivors = SurvivorLog(scfg.get('class_markers', ['survivor', 'printed_person']),
                            int(scfg.get('keep', 300)))
    ros = None
    if not args.no_ros:
        from .ros_bridge import RosThread
        ros = RosThread(model, cfg['topics'],
                        int(cfg.get('ui', {}).get('rosout_min_level', 30)),
                        arena, cfg.get('frames', {}),
                        float(mcfg.get('tf_period_s', 0.2)),
                        feed=feed, scenes=scenes, stats=stats, survivors=survivors,
                        camera_topic=cfg.get('camera', {}).get(
                            'topic', '/perception/debug/{camera}/image/compressed'),
                        camera_topics=cfg.get('camera', {}).get('topics', {}))
        ros.start()
    laptop_ws = os.path.expanduser(cfg.get('laptop', {}).get('workspace',
                                                             '~/hegotthatdawginhim'))
    local_env = HostEnv(laptop_ws, int(host['ros_domain_id']))
    context = {'robot': f"{host['user']}@{host['address']}",
               'rviz': share_file('arena.rviz')}
    win = MainWindow(cfg, commands, env, target.argv, model, name, arena=arena,
                     feed=feed, scenes=scenes, stats=stats, local_env=local_env,
                     context=context, local_argv_fn=LocalTarget().argv,
                     survivors=survivors)
    win.show()
    # Let Ctrl-C in the terminal close the window.
    signal.signal(signal.SIGINT, lambda *_: app.quit())
    try:
        return app.exec_()
    finally:
        if ros is not None:
            ros.stop()


if __name__ == '__main__':
    sys.exit(main())
