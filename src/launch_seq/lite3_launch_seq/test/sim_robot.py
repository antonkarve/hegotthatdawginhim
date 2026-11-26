#!/usr/bin/env python3
"""
Simulated robot for the P2 closed-loop tests (plan P2, T2). Test-only.

The robot turns on the spot by the yaw rate it receives on the robot output
topic, after a delay and below a smallest rate it ignores. It publishes:

  /camera/color/image_raw   640 x 480 bgr8, 15 Hz, and its /compressed
                            JPEG: a window into a real arena panorama at
                            the current yaw, at the robot camera's angular
                            scale (HFOV 69.6 deg)
  /imu/data                 50 Hz, angular_velocity.z = yaw rate + bias,
                            orientation = true yaw
  /sim/yaw_deg              std_msgs/Float64, 50 Hz: true yaw, for tests

and takes /sim/reset (std_msgs/String, JSON with any of bearing_deg,
ball_radius, hide_ball, delay, min_rate, gyro_bias): new world and
dynamics, robot still at yaw 0.

World and dynamics are plain classes, testable without ROS.
"""

import argparse
import array
import collections
import json
import math
import os
from typing import Optional, Tuple

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
PANORAMA = os.path.join(HERE, 'fixtures', 'arena_panorama.jpg')
# Ball in the panorama, found by the colour detector (2026-11-26).
PANORAMA_BALL = (767.7, 225.2, 31.8)
W, H = 640, 480
DEG_PER_PX = 69.6 / W          # robot front camera, docs/SPEC.md section 3
BALL_ROW = 200                 # ball row in the view, near the horizon


class World:
    """The arena around the robot, rendered as the front camera sees it."""

    def __init__(self, ball_radius_px: float, bearing_deg: float,
                 hide_ball: bool = False, pano_path: str = PANORAMA,
                 ball: Tuple[float, float, float] = PANORAMA_BALL) -> None:
        """
        Scale the panorama so the ball has ball_radius_px.

        bearing_deg: direction of the ball from the robot's heading at
        yaw 0, counter-clockwise positive (REP 103): positive is left.
        """
        pano = cv2.imread(pano_path, cv2.IMREAD_COLOR)
        if pano is None:
            raise FileNotFoundError(pano_path)
        s = ball_radius_px / ball[2]
        img = cv2.resize(pano, None, fx=s, fy=s,
                         interpolation=cv2.INTER_AREA if s < 1
                         else cv2.INTER_LINEAR)
        bx, by = ball[0] * s, ball[1] * s
        if hide_ball:
            mask = np.zeros(img.shape[:2], np.uint8)
            cv2.circle(mask, (int(round(bx)), int(round(by))),
                       int(math.ceil(ball_radius_px * 1.4)), 255, -1)
            img = cv2.inpaint(img, mask, 5, cv2.INPAINT_TELEA)
        # Margins so any yaw within +-120 deg of the ball has a full view.
        mx = int(120.0 / DEG_PER_PX) + W
        my = H
        self.img = cv2.copyMakeBorder(img, my, my, mx, mx,
                                      cv2.BORDER_REPLICATE)
        self.bx, self.by = bx + mx, by + my
        self.bearing_deg = bearing_deg

    def ball_x_in_view(self, yaw_rad: float) -> float:
        """Ball centre x in the camera image at this yaw (may be outside)."""
        return W / 2.0 - (self.bearing_deg - math.degrees(yaw_rad)) \
            / DEG_PER_PX

    def view(self, yaw_rad: float) -> np.ndarray:
        """Camera image (640 x 480 BGR) at this yaw."""
        x0 = int(round(self.bx - self.ball_x_in_view(yaw_rad)))
        y0 = int(round(self.by - BALL_ROW))
        return self.img[y0:y0 + H, x0:x0 + W].copy()


class Dynamics:
    """Yaw-only robot: delayed response, ignores rates below min_rate."""

    def __init__(self, delay_s: float, min_rate: float, gyro_bias: float,
                 yaw0: float = 0.0) -> None:
        """Start still at yaw0 (radians)."""
        self.delay_s = delay_s
        self.min_rate = min_rate
        self.gyro_bias = gyro_bias
        self.yaw = yaw0
        self.rate = 0.0
        self._cmds = collections.deque()
        self._applied = 0.0

    def command(self, t: float, w: float) -> None:
        """Record a yaw-rate command received at time t."""
        self._cmds.append((t, w))

    def step(self, t: float, dt: float) -> float:
        """Advance to time t by dt; return the yaw rate applied."""
        while self._cmds and self._cmds[0][0] <= t - self.delay_s:
            self._applied = self._cmds.popleft()[1]
        w = self._applied if abs(self._applied) >= self.min_rate else 0.0
        self.rate = w
        self.yaw += w * dt
        return w

    @property
    def gyro(self) -> float:
        """Measured yaw rate, with bias."""
        return self.rate + self.gyro_bias


def main(argv: Optional[list] = None) -> None:
    """Run the simulated robot as a ROS node."""
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[1])
    ap.add_argument('--robot-topic', default='/cmd_vel')
    ap.add_argument('--bearing-deg', type=float, default=0.0)
    ap.add_argument('--ball-radius', type=float, default=20.0)
    ap.add_argument('--hide-ball', action='store_true')
    ap.add_argument('--delay', type=float, default=0.15)
    ap.add_argument('--min-rate', type=float, default=0.05)
    ap.add_argument('--gyro-bias', type=float, default=0.0)
    args, _ = ap.parse_known_args(argv)

    import rclpy
    from geometry_msgs.msg import Twist
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CompressedImage, Image, Imu
    from std_msgs.msg import Float64, String

    cfg = {'bearing_deg': args.bearing_deg, 'ball_radius': args.ball_radius,
           'hide_ball': args.hide_ball, 'delay': args.delay,
           'min_rate': args.min_rate, 'gyro_bias': args.gyro_bias}
    sim = {}

    def build() -> None:
        sim['world'] = World(cfg['ball_radius'], cfg['bearing_deg'],
                             cfg['hide_ball'])
        sim['dyn'] = Dynamics(cfg['delay'], cfg['min_rate'],
                              cfg['gyro_bias'])

    build()
    rclpy.init()
    node = rclpy.create_node('sim_robot')
    clock = node.get_clock()

    def now() -> float:
        return clock.now().nanoseconds * 1e-9

    node.create_subscription(
        Twist, args.robot_topic,
        lambda m: sim['dyn'].command(now(), float(m.angular.z)), 10)

    def reset(msg) -> None:
        cfg.update(json.loads(msg.data))
        build()
        node.get_logger().info(f'sim reset: {cfg}')

    node.create_subscription(String, '/sim/reset', reset, 10)
    pub_img = node.create_publisher(Image, '/camera/color/image_raw',
                                    qos_profile_sensor_data)
    pub_jpg = node.create_publisher(CompressedImage,
                                    '/camera/color/image_raw/compressed',
                                    qos_profile_sensor_data)
    pub_imu = node.create_publisher(Imu, '/imu/data',
                                    qos_profile_sensor_data)
    pub_yaw = node.create_publisher(Float64, '/sim/yaw_deg', 10)
    last = [now()]

    def physics() -> None:
        t = now()
        sim['dyn'].step(t, t - last[0])
        last[0] = t

    def camera() -> None:
        bgr = sim['world'].view(sim['dyn'].yaw)
        msg = Image()
        msg.header.stamp = clock.now().to_msg()
        msg.header.frame_id = 'camera_color_optical_frame'
        msg.height, msg.width = bgr.shape[:2]
        msg.encoding = 'bgr8'
        msg.step = msg.width * 3
        # array.array, not bytes: rclpy converts bytes element by element
        # (about 130 ms per frame here, 2026-11-26), starving the timers.
        msg.data = array.array('B', bgr.tobytes())
        pub_img.publish(msg)
        jpg = CompressedImage()
        jpg.header = msg.header
        jpg.format = 'jpeg'
        jpg.data = array.array('B', cv2.imencode('.jpg', bgr)[1].tobytes())
        pub_jpg.publish(jpg)

    def imu() -> None:
        msg = Imu()
        msg.header.stamp = clock.now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.angular_velocity.z = sim['dyn'].gyro
        yaw = sim['dyn'].yaw
        msg.orientation.z = math.sin(yaw / 2.0)
        msg.orientation.w = math.cos(yaw / 2.0)
        pub_imu.publish(msg)
        pub_yaw.publish(Float64(data=math.degrees(sim['dyn'].yaw)))

    node.create_timer(0.01, physics)
    node.create_timer(1.0 / 15.0, camera)
    node.create_timer(1.0 / 50.0, imu)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
