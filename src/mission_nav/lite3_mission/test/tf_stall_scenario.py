"""
Slow-subscriber stall scenario for odom_bridge (overnight plan L1).

Run inside a private network namespace (``unshare -rn``), where only the
loopback exists and ``tc`` may be used without root. The namespace runs:

- a feeder publishing /leg_odom2 and /imu/data at 20 Hz,
- odom_bridge with its package config, under the Fast DDS profile given,
- a slow reliable /tf subscriber on UDP only, at a fixed port whose traffic
  is throttled to 16 kbit/s with a deep queue: packets wait in the kernel,
  the sender's socket buffer fills and its sendto() blocks, as on a
  congested Wi-Fi link to the laptop,
- a fast /tf listener, under the same profile as odom_bridge, sampling at
  10 Hz the age of the newest odom -> base_footprint it has (what Nav2's
  transform lookups see).

Prints one JSON line: median, p95 and max age, and the received rate.

    unshare -rn python3 tf_stall_scenario.py --profile <xml or none> \
        --params <mission_nav.yaml>
"""

import argparse
import json
import os
import signal
import statistics
import subprocess
import sys
import tempfile
import time

SLOW_PORT = 17900
FEED_HZ = 20.0
SLOW_PROFILE = f"""<?xml version="1.0" encoding="UTF-8" ?>
<profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">
  <transport_descriptors>
    <transport_descriptor>
      <transport_id>udp_only</transport_id>
      <type>UDPv4</type>
    </transport_descriptor>
  </transport_descriptors>
  <participant profile_name="slow" is_default_profile="true">
    <rtps>
      <userTransports><transport_id>udp_only</transport_id></userTransports>
      <useBuiltinTransports>false</useBuiltinTransports>
      <defaultUnicastLocatorList>
        <locator><udpv4><address>127.0.0.1</address>
          <port>{SLOW_PORT}</port></udpv4></locator>
      </defaultUnicastLocatorList>
    </rtps>
  </participant>
</profiles>
"""


def _tf_qos():
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    return QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                      durability=DurabilityPolicy.VOLATILE)


def role_feeder() -> None:
    """Publish leg odometry and IMU stamped with the local clock."""
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Imu
    rclpy.init()
    node = rclpy.create_node('stall_feeder')
    odom_pub = node.create_publisher(Odometry, '/leg_odom2',
                                     qos_profile_sensor_data)
    imu_pub = node.create_publisher(Imu, '/imu/data', qos_profile_sensor_data)

    def tick():
        stamp = node.get_clock().now().to_msg()
        imu = Imu()
        imu.header.stamp = stamp
        imu.header.frame_id = 'base_link'
        imu.orientation.w = 1.0
        imu_pub.publish(imu)
        odom = Odometry()
        odom.header.stamp = stamp
        odom.pose.pose.orientation.w = 1.0
        odom_pub.publish(odom)

    node.create_timer(1.0 / FEED_HZ, tick)
    rclpy.spin(node)


def role_slow() -> None:
    """Subscribe to /tf reliably; the throttled port makes it slow."""
    import rclpy
    from tf2_msgs.msg import TFMessage
    rclpy.init()
    node = rclpy.create_node('stall_slow_subscriber')
    node.create_subscription(TFMessage, '/tf', lambda _: None, _tf_qos())
    rclpy.spin(node)


def role_listener(duration_s: float, skip_s: float) -> None:
    """Sample the age of the newest odom -> base_footprint; print JSON."""
    import rclpy
    from tf2_msgs.msg import TFMessage
    rclpy.init()
    node = rclpy.create_node('stall_fast_listener')
    newest = [None]
    received = [0]
    samples = []
    start = time.monotonic()

    def now_s() -> float:
        return node.get_clock().now().nanoseconds * 1e-9

    def on_tf(msg) -> None:
        for t in msg.transforms:
            if t.child_frame_id != 'base_footprint':
                continue
            s = t.header.stamp.sec + t.header.stamp.nanosec * 1e-9
            if newest[0] is None or s > newest[0]:
                newest[0] = s
            if time.monotonic() - start >= skip_s:
                received[0] += 1

    def sample() -> None:
        if time.monotonic() - start >= skip_s:
            samples.append(float('inf') if newest[0] is None
                           else now_s() - newest[0])

    node.create_subscription(TFMessage, '/tf', on_tf, _tf_qos())
    node.create_timer(0.1, sample)
    while time.monotonic() - start < duration_s:
        rclpy.spin_once(node, timeout_sec=0.05)
    ages = sorted(samples)
    result = {'samples': len(ages),
              'median_age_s': statistics.median(ages) if ages else None,
              'p95_age_s': ages[int(0.95 * (len(ages) - 1))] if ages else None,
              'max_age_s': ages[-1] if ages else None,
              'rate_hz': received[0] / max(duration_s - skip_s, 1e-9)}
    print(json.dumps(result), flush=True)


def _sh(cmd: str) -> None:
    subprocess.run(cmd, shell=True, check=True)


def orchestrate(profile: str, params: str, duration_s: float,
                skip_s: float, throttle: bool) -> int:
    """Set up the namespace network and run all roles; print the result."""
    _sh('ip link set lo up && ip link set lo multicast on')
    subprocess.run('ip route add 224.0.0.0/4 dev lo', shell=True,
                   stderr=subprocess.DEVNULL)
    if throttle:
        # Only the slow subscriber's port goes to the throttled band; prio's
        # default priomap never uses band 3 for other traffic.
        _sh('tc qdisc add dev lo root handle 1: prio')
        _sh('tc qdisc add dev lo parent 1:3 handle 30: '
            'tbf rate 16kbit burst 2kb limit 4mb')
        _sh('tc filter add dev lo parent 1: protocol ip prio 1 u32 '
            f'match ip dport {SLOW_PORT} 0xffff flowid 1:3')
    base = dict(os.environ)
    base.pop('FASTRTPS_DEFAULT_PROFILES_FILE', None)
    base.pop('RMW_FASTRTPS_PUBLICATION_MODE', None)
    base['ROS_LOCALHOST_ONLY'] = '0'
    under_test = dict(base)
    if profile != 'none':
        under_test['FASTRTPS_DEFAULT_PROFILES_FILE'] = profile
    tmp = tempfile.NamedTemporaryFile('w', suffix='.xml', delete=False)
    tmp.write(SLOW_PROFILE)
    tmp.close()
    slow_env = dict(base, FASTRTPS_DEFAULT_PROFILES_FILE=tmp.name)
    me = [sys.executable, os.path.abspath(__file__)]
    quiet = {'stdout': subprocess.DEVNULL, 'stderr': subprocess.DEVNULL,
             'start_new_session': True}
    procs = [
        subprocess.Popen(me + ['--role', 'feeder'], env=base, **quiet),
        subprocess.Popen(['ros2', 'run', 'lite3_mission', 'odom_bridge_node',
                          '--ros-args', '--params-file', params],
                         env=under_test, **quiet),
        subprocess.Popen(me + ['--role', 'slow'], env=slow_env, **quiet),
    ]
    try:
        out = subprocess.run(
            me + ['--role', 'listener', '--duration', str(duration_s),
                  '--skip', str(skip_s)],
            env=under_test, capture_output=True, text=True,
            timeout=duration_s + 60)
        print(out.stdout.strip().splitlines()[-1] if out.stdout.strip()
              else json.dumps({'error': out.stderr[-500:]}), flush=True)
        return out.returncode
    finally:
        for p in procs:
            try:
                os.killpg(p.pid, signal.SIGINT)
            except ProcessLookupError:
                pass
        time.sleep(1.0)
        for p in procs:
            try:
                os.killpg(p.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
        os.unlink(tmp.name)


def main() -> int:
    """Parse arguments and run a role or the whole scenario."""
    ap = argparse.ArgumentParser()
    ap.add_argument('--role', default='orchestrate',
                    choices=['orchestrate', 'feeder', 'slow', 'listener'])
    ap.add_argument('--profile', default='none')
    ap.add_argument('--params', default='')
    ap.add_argument('--duration', type=float, default=45.0)
    ap.add_argument('--skip', type=float, default=20.0,
                    help='seconds before sampling: the socket buffer fills')
    ap.add_argument('--no-throttle', action='store_true')
    a = ap.parse_args()
    if a.role == 'feeder':
        role_feeder()
    elif a.role == 'slow':
        role_slow()
    elif a.role == 'listener':
        role_listener(a.duration, a.skip)
    else:
        return orchestrate(a.profile, a.params, a.duration, a.skip,
                           not a.no_throttle)
    return 0


if __name__ == '__main__':
    sys.exit(main())
