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

from .core.commands import HostEnv, load_commands
from .core.model import RunModel
from .core.ssh import LocalTarget, SshTarget


def default_config() -> str:
    """Return the installed config/dashboard.yaml."""
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory('lite3_dashboard'),
                        'config', 'dashboard.yaml')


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
        env = HostEnv(host['workspace'], int(host['ros_domain_id']))
        name = target.destination

    from python_qt_binding.QtWidgets import QApplication
    from .ui.main_window import MainWindow

    app = QApplication(sys.argv[:1])
    model = RunModel(int(cfg.get('ui', {}).get('alerts_max', 300)))
    ros = None
    if not args.no_ros:
        from .ros_bridge import RosThread
        ros = RosThread(model, cfg['topics'],
                        int(cfg.get('ui', {}).get('rosout_min_level', 30)))
        ros.start()
    win = MainWindow(cfg, commands, env, target.argv, model, name)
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
