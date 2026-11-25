"""
Odometry bridge node (PLAN_P1_MISSION_NAV.md, decision P1-D1).

Turns the robot's leg odometry and IMU into a usable odom frame: restamps
both from the robot clock onto the local ROS clock, takes heading and
position from leg odometry and roll/pitch from the IMU, and publishes
odom -> base_footprint -> base_link TF and odometry for Nav2.

With odom_source "scan", position comes from scan matching on the 2D slice
(core/scan_odom.py) instead of leg odometry; heading stays leg odometry's.
For the AI gait, whose leg odometry reports false translation (history
2026-11-22). Default "leg".
"""

from collections import deque
import math
from typing import Deque, Optional, Tuple

from builtin_interfaces.msg import Time
from geometry_msgs.msg import Quaternion, TransformStamped
from lite3_mission_nav_common.ros_params import (
    BOOL, DOUBLE, INTEGER, STRING, declare_typed)
from lite3_mission_nav_common.imu_guard import ImuGuard, imu_stamp_s
from lite3_mission_nav_common.spin import run
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan
from tf2_ros import TransformBroadcaster

from lite3_mission.core.clock_sync import OffsetEstimator
from lite3_mission.core.frames import rpy_from_quat, split_pose
from lite3_mission.core.pose_jump import JumpFilter
from lite3_mission.core.scan_odom import (
    scan_points, ScanOdometry, ScanOdomParams)
from lite3_mission.core.tilt_buffer import TiltBuffer
from lite3_mission.core.tilt_fallback import TiltFallback


def _seconds(stamp: Time) -> float:
    return stamp.sec + stamp.nanosec * 1e-9


def _stamp(seconds: float) -> Time:
    sec = int(seconds // 1)
    return Time(sec=sec, nanosec=int(round((seconds - sec) * 1e9)) % 10**9)


def _quat(q: Tuple[float, float, float, float]) -> Quaternion:
    return Quaternion(x=q[0], y=q[1], z=q[2], w=q[3])


class OdomBridgeNode(Node):
    """Publishes odom -> base_footprint -> base_link from leg odom and IMU."""

    def __init__(self) -> None:
        super().__init__('odom_bridge')
        self._params = declare_typed(self, {
            'leg_odom_topic': STRING,
            'imu_topic': STRING,
            'imu_norm_tol': DOUBLE,
            'imu_max_rate_rps': DOUBLE,
            'imu_max_gap_s': DOUBLE,
            'imu_confirm_samples': INTEGER,
            'odom_topic': STRING,
            'odom_frame': STRING,
            'footprint_frame': STRING,
            'base_frame': STRING,
            'offset_window_s': DOUBLE,
            'offset_reset_s': DOUBLE,
            'use_imu_tilt': BOOL,
            'imu_max_age_s': DOUBLE,
            'imu_buffer_s': DOUBLE,
            'imu_fallback_s': DOUBLE,
            'warn_throttle_s': DOUBLE,
            'odom_queue_depth': INTEGER,
            'jump_filter_enabled': BOOL,
            'jump_speed_mps': DOUBLE,
            'jump_margin_m': DOUBLE,
            'odom_source': STRING,
            'scan_topic': STRING,
            'scan_max_residual_m': DOUBLE,
            'scan_max_step_m': DOUBLE,
            'scan_min_points': INTEGER,
            'scan_history_s': DOUBLE,
        })
        p = self._params
        self._offset = OffsetEstimator(p['offset_window_s'],
                                       p['offset_reset_s'])
        self._imu = TiltBuffer(p['imu_buffer_s'])
        self._imu_guard = ImuGuard(
            p['imu_norm_tol'], p['imu_max_rate_rps'], p['imu_max_gap_s'],
            p['imu_confirm_samples'])
        self._fallback = TiltFallback(p['imu_fallback_s'])
        self._last_stamp: Optional[float] = None
        self._jump: Optional[JumpFilter] = None
        if p['jump_filter_enabled']:
            self._jump = JumpFilter(p['jump_speed_mps'], p['jump_margin_m'])
        self._tf = TransformBroadcaster(self)
        self._odom_pub = self.create_publisher(
            Odometry, p['odom_topic'], p['odom_queue_depth'])
        self._odom_sub = self.create_subscription(
            Odometry, p['leg_odom_topic'], self._on_leg_odom,
            qos_profile_sensor_data)
        self._imu_sub = self.create_subscription(
            Imu, p['imu_topic'], self._on_imu, qos_profile_sensor_data)
        if p['odom_source'] not in ('leg', 'scan'):
            raise ValueError("odom_source must be 'leg' or 'scan'")
        self._scan_odom: Optional[ScanOdometry] = None
        # (corrected stamp, leg x, leg y, leg yaw), oldest first.
        self._leg_hist: Deque[Tuple[float, float, float, float]] = deque()
        if p['odom_source'] == 'scan':
            self._scan_odom = ScanOdometry(ScanOdomParams(
                max_residual_m=p['scan_max_residual_m'],
                max_step_m=p['scan_max_step_m'],
                min_points=p['scan_min_points']))
            self._scan_sub = self.create_subscription(
                LaserScan, p['scan_topic'], self._on_scan,
                qos_profile_sensor_data)
            self.get_logger().info(
                f'odom_bridge: position from scan matching on '
                f'{p["scan_topic"]}')
        self.get_logger().info('odom_bridge started')

    def _on_imu(self, msg: Imu) -> None:
        q = msg.orientation
        if not self._imu_guard.accept(imu_stamp_s(msg),
                                      (q.x, q.y, q.z, q.w)):
            return
        roll, pitch, _ = rpy_from_quat((q.x, q.y, q.z, q.w))
        self._imu.add(_seconds(msg.header.stamp), roll, pitch)

    def _on_leg_odom(self, msg: Odometry) -> None:
        receive = self.get_clock().now().nanoseconds * 1e-9
        if receive == 0.0:
            return  # no /clock yet in bag replay
        stamp = _seconds(msg.header.stamp)
        self._offset.update(receive, stamp)
        corrected_s = self._offset.correct(stamp)
        if self._last_stamp is not None and corrected_s <= self._last_stamp:
            # Out-of-order or repeated message: TF would reject it as old.
            return
        previous_stamp = self._last_stamp
        self._last_stamp = corrected_s
        corrected = _stamp(corrected_s)

        roll = pitch = 0.0
        if self._params['use_imu_tilt']:
            match = self._imu.tilt_at(stamp, self._params['imu_max_age_s'])
            tilt = self._fallback.decide(stamp, match)
            if tilt is None:
                # Not stored as the last stamp, so the next sample is used.
                self._last_stamp = previous_stamp
                return
            if match is None:
                self.get_logger().warn(
                    'no IMU sample near leg odometry stamp for over '
                    f'{self._params["imu_fallback_s"]} s; tilt set to 0',
                    throttle_duration_sec=self._params['warn_throttle_s'])
            roll, pitch = tilt

        pos = msg.pose.pose.position
        q = msg.pose.pose.orientation
        _, _, yaw = rpy_from_quat((q.x, q.y, q.z, q.w))
        x, y = pos.x, pos.y
        if self._jump is not None:
            jumps = self._jump.jumps
            x, y = self._jump.update(stamp, x, y)
            if self._jump.jumps != jumps:
                self.get_logger().warn(
                    f'leg odometry jumped {self._jump.last_jump_m:.2f} m in '
                    'one sample (estimator switch); removed')
        if self._scan_odom is not None:
            self._leg_hist.append((corrected_s, x, y, yaw))
            while self._leg_hist and self._leg_hist[0][0] < \
                    corrected_s - self._params['scan_history_s']:
                self._leg_hist.popleft()
            x += self._scan_odom.offset[0]
            y += self._scan_odom.offset[1]
        footprint, base = split_pose(x, y, pos.z, yaw, roll, pitch)
        self._publish(msg, corrected, footprint, base)

    def _leg_at(self, t: float) -> Optional[Tuple[float, float, float]]:
        """Leg pose (x, y, yaw) at corrected time t, interpolated."""
        h = self._leg_hist
        if not h or t < h[0][0] or t > h[-1][0] + 0.2:
            return None
        if t >= h[-1][0]:
            return h[-1][1:]
        for a, b in zip(h, list(h)[1:]):
            if a[0] <= t <= b[0]:
                f = (t - a[0]) / max(b[0] - a[0], 1e-9)
                dyaw = math.atan2(math.sin(b[3] - a[3]), math.cos(b[3] - a[3]))
                return (a[1] + f * (b[1] - a[1]), a[2] + f * (b[2] - a[2]),
                        a[3] + f * dyaw)
        return None

    def _on_scan(self, msg: LaserScan) -> None:
        leg = self._leg_at(_seconds(msg.header.stamp))
        if leg is None:
            return
        pts = scan_points(msg.ranges, msg.angle_min, msg.angle_increment,
                          msg.range_min, msg.range_max)
        self._scan_odom.update(pts, *leg)
        so = self._scan_odom
        self.get_logger().info(
            f'scan odometry: {so.accepted} matched, {so.rejected} rejected, '
            f'offset ({so.offset[0]:+.2f}, {so.offset[1]:+.2f}) m',
            throttle_duration_sec=self._params['warn_throttle_s'])

    def _publish(self, msg: Odometry, stamp: Time, footprint, base) -> None:
        p = self._params
        to_footprint = TransformStamped()
        to_footprint.header.stamp = stamp
        to_footprint.header.frame_id = p['odom_frame']
        to_footprint.child_frame_id = p['footprint_frame']
        to_footprint.transform.translation.x = footprint.x
        to_footprint.transform.translation.y = footprint.y
        to_footprint.transform.rotation = _quat(footprint.quaternion())

        to_base = TransformStamped()
        to_base.header.stamp = stamp
        to_base.header.frame_id = p['footprint_frame']
        to_base.child_frame_id = p['base_frame']
        to_base.transform.translation.z = base.z
        to_base.transform.rotation = _quat(base.quaternion())
        self._tf.sendTransform([to_footprint, to_base])

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = p['odom_frame']
        odom.child_frame_id = p['footprint_frame']
        odom.pose.pose.position.x = footprint.x
        odom.pose.pose.position.y = footprint.y
        odom.pose.pose.orientation = _quat(footprint.quaternion())
        odom.pose.covariance = msg.pose.covariance
        # Leg odometry twist is in the body frame (verified on the bag).
        odom.twist = msg.twist
        self._odom_pub.publish(odom)


def main(args=None) -> None:
    """Run the odometry bridge node."""
    run(OdomBridgeNode, args)


if __name__ == '__main__':
    main()
