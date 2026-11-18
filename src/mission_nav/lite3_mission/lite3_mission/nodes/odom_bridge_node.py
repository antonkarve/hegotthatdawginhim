"""
Odometry bridge node (PLAN_P1_MISSION_NAV.md, decision P1-D1).

Turns the robot's leg odometry and IMU into a usable odom frame: restamps
both from the robot clock onto the local ROS clock, takes heading and
position from leg odometry and roll/pitch from the IMU, and publishes
odom -> base_footprint -> base_link TF and odometry for Nav2.
"""

from typing import Optional, Tuple

from builtin_interfaces.msg import Time
from geometry_msgs.msg import Quaternion, TransformStamped
from lite3_mission_nav_common.ros_params import (
    BOOL, DOUBLE, INTEGER, STRING, declare_typed)
from lite3_mission_nav_common.spin import run
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from tf2_ros import TransformBroadcaster

from lite3_mission.core.clock_sync import OffsetEstimator
from lite3_mission.core.frames import rpy_from_quat, split_pose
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
        })
        p = self._params
        self._offset = OffsetEstimator(p['offset_window_s'],
                                       p['offset_reset_s'])
        self._imu = TiltBuffer(p['imu_buffer_s'])
        self._fallback = TiltFallback(p['imu_fallback_s'])
        self._last_stamp: Optional[float] = None
        self._tf = TransformBroadcaster(self)
        self._odom_pub = self.create_publisher(
            Odometry, p['odom_topic'], p['odom_queue_depth'])
        self._odom_sub = self.create_subscription(
            Odometry, p['leg_odom_topic'], self._on_leg_odom,
            qos_profile_sensor_data)
        self._imu_sub = self.create_subscription(
            Imu, p['imu_topic'], self._on_imu, qos_profile_sensor_data)
        self.get_logger().info('odom_bridge started')

    def _on_imu(self, msg: Imu) -> None:
        q = msg.orientation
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
        footprint, base = split_pose(pos.x, pos.y, pos.z, yaw, roll, pitch)
        self._publish(msg, corrected, footprint, base)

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
