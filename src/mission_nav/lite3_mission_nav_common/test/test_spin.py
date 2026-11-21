"""Tests for spin.run: a repeated stop signal must not cut cleanup short."""

import os
import signal
import subprocess
import sys
import textwrap
import time

NODE_SCRIPT = textwrap.dedent('''
    import sys, time
    from rclpy.node import Node
    from lite3_mission_nav_common.spin import run

    class Slow(Node):
        def __init__(self):
            super().__init__('spin_test_node')
            print('ready', flush=True)

        def destroy_node(self):
            # Stands in for the locomotion manager's zero-velocity burst.
            time.sleep(1.0)
            print('cleanup done', flush=True)
            super().destroy_node()

    run(Slow)
''')


def _start():
    env = dict(os.environ, ROS_LOCALHOST_ONLY='1', ROS_DOMAIN_ID='78')
    proc = subprocess.Popen([sys.executable, '-c', NODE_SCRIPT],
                            stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                            text=True, env=env)
    assert proc.stdout.readline().strip() == 'ready'
    return proc


def test_second_sigint_during_cleanup_is_ignored():
    proc = _start()
    proc.send_signal(signal.SIGINT)
    time.sleep(0.3)                 # now inside destroy_node's sleep
    proc.send_signal(signal.SIGINT)
    out, _ = proc.communicate(timeout=10)
    assert 'cleanup done' in out, out
    assert 'Traceback' not in out, out
    assert proc.returncode == 0


def test_single_sigterm_runs_cleanup():
    proc = _start()
    proc.send_signal(signal.SIGTERM)
    out, _ = proc.communicate(timeout=10)
    assert 'cleanup done' in out, out
    assert proc.returncode == 0
