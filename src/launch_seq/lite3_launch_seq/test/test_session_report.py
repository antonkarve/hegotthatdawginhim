"""Session report (plan P2, appendix F): gyro, holds, response, attempts."""

import math
import os
import sys
from types import SimpleNamespace as NS

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(HERE), 'tools'))
import session_report as sr  # noqa: E402


def turn_90(rate=0.5, hz=50):
    """IMU (t, wz): 2 s still, a 90 deg left turn at rate, 2 s still."""
    dur = math.radians(90.0) / rate
    out, t = [], 0.0
    while t < 4.0 + dur:
        out.append((t, rate if 2.0 <= t < 2.0 + dur else 0.0))
        t += 1.0 / hz
    return out


def test_integrated_yaw_and_holds():
    """A 90 deg turn integrates to about 90 deg; two holds found."""
    imu = turn_90()
    yaw = sr.integrate_yaw(imu)
    assert yaw[-1][1] == pytest.approx(90.0, abs=1.0)
    h = sr.holds(imu, yaw)
    assert len(h) == 2
    assert h[0][1] == pytest.approx(0.0, abs=0.5)
    assert h[1][1] == pytest.approx(90.0, abs=1.0)


def test_gaps_not_integrated():
    """A gap longer than max_dt adds nothing."""
    yaw = sr.integrate_yaw([(0.0, 1.0), (1.0, 1.0)], max_dt=0.2)
    assert yaw[-1][1] == 0.0


def test_response_share_and_delay():
    """Robot follows each burst 0.2 s late; one burst it ignores."""
    cmds, imu = [], []
    t = 0.0
    while t < 6.0:
        w = -0.18 if 1.0 <= t < 1.5 else (0.18 if 4.0 <= t < 4.5 else 0.0)
        if w:
            cmds.append((t, w))
        g = -0.18 if 1.2 <= t < 1.7 else 0.0       # second burst ignored
        imu.append((t, g))
        t += 0.02
    share, delay = sr.response(cmds, imu)
    assert 0.3 < share < 0.7
    assert delay == pytest.approx(0.2, abs=0.03)


def _status(s, err=0.0, reason=''):
    return NS(status=s, error_px=err, reason=reason)


def _twist(z, x=0.0):
    return NS(linear=NS(x=x, y=0.0, z=0.0),
              angular=NS(x=0.0, y=0.0, z=z))


def test_attempts():
    """One entry: ALIGNED after 4 s, 2 nudges, quiet 0.4 s after leaving."""
    states = [(0.0, 6), (10.0, sr.LAUNCH_ALIGN), (20.0, 7)]
    status = [(10.1, _status(2, 200, 'turning')),
              (12.0, _status(2, 40, 'nudging')),
              (12.5, _status(2, 40, 'settling')),
              (13.0, _status(2, 15, 'nudging')),
              (14.0, _status(3, 3.0, 'centred within 12 px for 1.0 s'))]
    cmds = [(10.0 + 0.05 * i, _twist(-0.2)) for i in range(60)]
    cmds += [(20.2, _twist(0.0)), (20.4, _twist(0.0))]
    a = sr.attempts(states, status, cmds)
    assert len(a) == 1
    a = a[0]
    assert a['result'] == 'ALIGNED'
    assert a['time_to_result_s'] == pytest.approx(4.0)
    assert a['nudges'] == 2 and a['non_yaw_commands'] == 0
    assert a['max_cmd'] == pytest.approx(0.2)
    assert a['launch_seq_cmds_after_leaving_s'] == pytest.approx(0.4)


def test_non_yaw_command_flagged():
    """Any linear command inside the attempt is counted."""
    a = sr.attempts([(0.0, sr.LAUNCH_ALIGN)], [],
                    [(1.0, _twist(0.1, x=0.2))])[0]
    assert a['non_yaw_commands'] == 1 and a['result'] is None


def test_report_reads_a_bag(tmp_path, capsys):
    """A small bag with IMU, state, status and commands is summarised."""
    rosbag2_py = pytest.importorskip('rosbag2_py')
    from geometry_msgs.msg import Twist
    from lite3_interfaces.msg import LaunchStatus, MissionState
    from rclpy.serialization import serialize_message
    from sensor_msgs.msg import Imu
    path = str(tmp_path / 'bag')
    w = rosbag2_py.SequentialWriter()
    w.open(rosbag2_py.StorageOptions(uri=path, storage_id='sqlite3'),
           rosbag2_py.ConverterOptions('cdr', 'cdr'))
    for name, typ in (('/imu/data', 'sensor_msgs/msg/Imu'),
                      ('/mission/state', 'lite3_interfaces/msg/MissionState'),
                      ('/launch_seq/status',
                       'lite3_interfaces/msg/LaunchStatus'),
                      ('/launch_seq/cmd_vel', 'geometry_msgs/msg/Twist')):
        w.create_topic(rosbag2_py.TopicMetadata(
            name=name, type=typ, serialization_format='cdr'))
    ns = int(1e9)
    for t, wz in turn_90():
        m = Imu()
        m.angular_velocity.z = wz
        w.write('/imu/data', serialize_message(m), int(t * ns))
    w.write('/mission/state', serialize_message(
        MissionState(state=MissionState.STATE_LAUNCH_ALIGN)), int(1 * ns))
    tw = Twist()
    tw.angular.z = 0.5
    w.write('/launch_seq/cmd_vel', serialize_message(tw), int(2 * ns))
    w.write('/launch_seq/status', serialize_message(LaunchStatus(
        status=3, error_px=2.0, reason='centred')), int(3 * ns))
    del w
    sr.report(path)
    out = capsys.readouterr().out
    assert 'gyro yaw' in out and 'attempt: ' in out
    assert 'result ALIGNED' in out
    assert '/camera/color/image_raw/compressed: not recorded' in out
