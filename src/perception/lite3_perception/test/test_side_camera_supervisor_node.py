"""
Side-camera supervisor with a fake driver (spec 5; no camera, no robot).

The supervisor runs test/fake_v4l2_driver.py in place of v4l2_camera_node;
the devices are files in /dev/shm, so a device can appear mid-test. Checks
restarts after silence, a stubborn driver killed, a driver that exits, a
device that opens only later, and that no driver outlives the node.
"""

import os
import shutil
import tempfile
import threading
import time

from ament_index_python.packages import get_package_share_directory
from lite3_perception.contract_qos import ALERTS
from lite3_perception.nodes.side_camera_supervisor_node import (
    SideCameraSupervisorNode)
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from std_msgs.msg import String

SHARE = get_package_share_directory('lite3_perception')
FAKE = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                    'fake_v4l2_driver.py')


def wait(cond, timeout=10.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.05)
    return cond()


def _alive(pid):
    try:
        os.kill(pid, 0)
    except ProcessLookupError:
        return False
    # A zombie still answers kill(0); it has exited.
    with open(f'/proc/{pid}/stat') as f:
        return f.read().split(')')[-1].split()[0] != 'Z'


class Rig:
    def __init__(self, modes, devices_exist=True, sides=('left', 'right')):
        self.dir = tempfile.mkdtemp(prefix='supervisor_')
        os.environ['FAKE_DRIVER_DIR'] = self.dir
        for side, lines in modes.items():
            with open(os.path.join(self.dir, f'{side}.modes'), 'w') as f:
                f.write('\n'.join(lines) + '\n')
        tag = os.path.basename(self.dir)
        self.devices = {s: f'/dev/shm/{tag}_{s}' for s in ('left', 'right')}
        if devices_exist:
            for path in self.devices.values():
                self.make_device(path)
        params = {
            'side_cameras_path': os.path.join(SHARE, 'config',
                                              'side_cameras.yaml'),
            'left_device': self.devices['left'],
            'right_device': self.devices['right'],
            'sides': list(sides),
            'driver_executable': FAKE,
            'alerts_topic': '/perception/alerts',
            'check_period_s': 0.1,
            'startup_s': 6.0,
            'stale_s': 1.0,
            'kill_timeout_s': 1.0,
            'backoff_s': [0.3],
            'device_retry_s': 0.3,
            'status_log_period_s': 30.0,
        }
        self.node = SideCameraSupervisorNode(parameter_overrides=[
            Parameter(k, value=v) for k, v in params.items()])
        self.probe = rclpy.create_node('supervisor_probe')
        self.alerts = []
        self.probe.create_subscription(
            String, '/perception/alerts',
            lambda m: self.alerts.append(m.data), ALERTS)
        self.ex = SingleThreadedExecutor()
        self.ex.add_node(self.node)
        self.ex.add_node(self.probe)
        self.thread = threading.Thread(target=self.ex.spin, daemon=True)
        self.thread.start()

    @staticmethod
    def make_device(path):
        with open(path, 'w'):
            pass

    def pids(self, side):
        path = os.path.join(self.dir, f'{side}.pids')
        if not os.path.exists(path):
            return []
        with open(path) as f:
            return [int(p) for p in f.read().split()]

    def has_alert(self, *words):
        return any(all(w in a for w in words) for a in self.alerts)

    def close(self):
        self.ex.shutdown()
        self.thread.join(timeout=5.0)
        self.node.destroy_node()
        self.probe.destroy_node()
        for path in self.devices.values():
            if os.path.exists(path):
                os.remove(path)
        shutil.rmtree(self.dir, ignore_errors=True)


@pytest.fixture
def make():
    rclpy.init()
    made = []

    def build(*args, **kwargs):
        made.append(Rig(*args, **kwargs))
        return made[-1]
    yield build
    for r in made:
        r.close()
    rclpy.shutdown()


def test_both_drivers_start_and_publish(make):
    r = make({'left': ['ok'], 'right': ['ok']})
    assert wait(lambda: r.node.states() == {'left': 'running',
                                            'right': 'running'})
    assert r.has_alert('left', 'driver publishing')
    assert r.has_alert('right', 'driver publishing')
    assert len(r.pids('left')) == 1 and len(r.pids('right')) == 1


def test_silent_driver_is_restarted_and_the_other_side_untouched(make):
    r = make({'left': ['hang 1.0', 'ok'], 'right': ['ok']})
    assert wait(lambda: r.has_alert('left', 'no frames for 1 s'))
    assert wait(lambda: r.has_alert('left', 'driver publishing again'))
    assert len(r.pids('left')) == 2
    assert not _alive(r.pids('left')[0])
    assert len(r.pids('right')) == 1          # never restarted
    assert r.node.states()['right'] == 'running'


def test_driver_that_ignores_sigint_is_killed(make):
    r = make({'left': ['stubborn 1.0', 'ok']}, sides=('left',))
    assert wait(lambda: r.has_alert('left', 'driver publishing again'),
                15.0)
    assert len(r.pids('left')) == 2
    assert not _alive(r.pids('left')[0])


def test_driver_that_exits_is_restarted(make):
    r = make({'left': ['exit 1.0', 'ok']}, sides=('left',))
    assert wait(lambda: r.has_alert('left', 'driver exited'))
    assert wait(lambda: r.has_alert('left', 'driver publishing again'))


def test_device_that_does_not_open_waits_then_starts(make):
    r = make({'left': ['ok'], 'right': ['ok']}, devices_exist=False)
    assert wait(lambda: r.has_alert('left', 'device cannot be opened'))
    time.sleep(1.0)
    assert r.pids('left') == []               # no driver without a device
    Rig.make_device(r.devices['left'])
    assert wait(lambda: r.has_alert('left', 'device opens again'))
    assert wait(lambda: r.node.states()['left'] == 'running')
    assert r.node.states()['right'] == 'idle'
    assert r.pids('right') == []


def test_no_driver_outlives_the_node(make):
    r = make({'left': ['ok'], 'right': ['stubborn 100']})
    assert wait(lambda: r.node.states() == {'left': 'running',
                                            'right': 'running'})
    pids = r.pids('left') + r.pids('right')
    r.ex.shutdown()
    r.node.destroy_node()
    assert wait(lambda: not any(_alive(p) for p in pids), 5.0)
    r.node.destroy_node = lambda: None        # already destroyed
