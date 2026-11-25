"""
Fake robot for the P3 closed-loop simulation (P3-D8; not collected by pytest).

Run as a script: python3 fake_robot.py <arena name> [<x> <y> [<yaw>]].
It stands in for the Lite 3 and its drivers on an isolated ROS domain:

- integrates the locomotion manager's velocity output (/sim/cmd_vel,
  robot frame) into a planar pose on a synthetic arena (test/arenas.py);
- publishes /leg_odom2 and /imu/data stamped with a robot clock far behind
  ROS time (as the real robot does, spec 2.11), so the real odom_bridge and
  its clock correction run;
- publishes /mission_nav/scan (LaserScan in base_footprint), ray-cast from
  the arena, in place of the height slice;
- refuses any motion in which the body (0.57 x 0.39 m) would touch an
  occupied pixel, counts it on /sim/collisions, and publishes the true
  arena pose on /sim/pose;
- counts on /sim/leg_contacts the steps in which the robot moves with a
  wall inside the zone its rear knees reach at full swing, 0.15 m behind
  the body (owner, 2026-11-24). Such a contact does not stop the robot: on
  24 Nov the legs touched walls and every goal was still reached.

Optional robot models (environment variables, default off so existing runs
are unchanged), fitted from the 2026-11-21 AI-mode walk (history
2026-11-22):
- FAKE_ROBOT_GAIT=ai: the AI gait's response to a velocity command, per
  axis a dead time then a first-order lag (forward 0.08 s / 0.16 s, lateral
  0.08 s / 0.14 s, yaw 0.02 s / 0.06 s). Whether /cmd_vel maps 1:1 to
  velocity in the AI state is UNVERIFIED (fitted against the remote).
- FAKE_ROBOT_MAP=<map.yaml>: the world is a saved map in the arena frame
  (e.g. test/maps/arena_lab_real.yaml, from the real lab arena) instead of
  the synthetic arena; the arena name still sets the checks.
- FAKE_ROBOT_3D=lab|v63|flat: 3D sensing. The world gets heights (world3d.py:
  walls 0.56 m; with "lab" also the lab terrain and stairs); the robot stands
  on it (IMU roll and pitch from the ground under its feet) and publishes a
  /livox/points cloud from the real lidar mount (and that mount on
  /tf_static) instead of /mission_nav/scan, so the height slice runs. It
  also publishes the 8 x 8 ToF image (/mission_nav/tof, 32FC1, metres, NaN
  past range) from the mount in locomotion.yaml (UNVERIFIED mount).
- FAKE_ROBOT_ODOM=ai: AI-gait leg odometry error. False body velocity, a
  smoothed random process whose std grows with speed and turn rate, plus a
  sideways bias towards the turn, is integrated into the published
  /leg_odom2 pose (heading stays true). FAKE_ROBOT_SEED fixes the noise.
- FAKE_ROBOT_GZ=1 (with FAKE_ROBOT_3D): Gazebo renders the sensors
  (gz_world.py; the world is written from the same height world). The fake
  robot sends its true pose (with ground height and tilt) to Gazebo on
  /sim/gz/pose_cmd and relays the rendered data, restamped with ROS time
  and the real frames: the lidar cloud to /livox/points (no-return points
  dropped) and the ToF depth image, sampled along the zone rays, to
  /mission_nav/tof. FAKE_ROBOT_GZ_CAMERA=1 also relays the front camera
  (/camera/color/image_raw and camera_info, /camera/depth/image_raw 16UC1
  mm, and the colour image as JPEG on /camera/color/image_raw/compressed)
  and publishes the Orbbec frames on /tf_static.
  FAKE_ROBOT_SIDE_CAMERAS=<mount file in perception's extrinsics format>
  adds the two side cameras: /cam_left/image_raw, /cam_right/image_raw and
  their camera_info, in cam_<side>_optical_frame (those frames come from
  perception's static_frames node, not from here).
- FAKE_ROBOT_HEARTBEAT=1: velocity commands are obeyed only while the
  heartbeat code 0x21040001 arrives on /sim/simple_cmd (the robot stops
  1.7 s after the last one; P2 G3, 2026-11-20).
- FAKE_ROBOT_PROPS=<props.yaml> (test/props/): floor objects are obstacles
  (occupancy and heights); with FAKE_ROBOT_GZ, Gazebo also renders the
  wall prints (survivors, QR codes, hazard signs) and textured objects.
- FAKE_ROBOT_SCAN_FOV_DEG=<deg> (2D scan only): returns only within half
  this angle either side of straight ahead, as the real height slice gives
  (2026-11-24, run 1: returns from -69 to +62 degrees, none behind). The
  start-up map then begins at the robot, not behind it.
- FAKE_ROBOT_BODY_DROP=<m>, and std_msgs/Float32 on /sim/body_drop while
  running: the body, with the lidar and the ToF, is this much lower than
  the standing height, while /leg_odom2 keeps reporting the standing
  height (2026-11-24: leg odometry z holds one value per mode, so a robot
  that has crouched or sat sees the floor 0.20-0.25 m up in base_footprint).
- geometry_msgs/Pose2D on /sim/nudge: the robot shuffles by (x, y) metres
  in its own frame at 0.1 m/s without being commanded, as the real robot
  did by about 4 cm at the mode and gait changes before the start
  (2026-11-24, runs 1 and 3). Leg odometry reports the move.
- std_msgs/Bool on /sim/lidar_cover: true drapes something over the lidar
  (a curtain, owner 2026-11-24): every cloud point lies within 0.2 m of
  the lidar, and the 2D scan has no return. false takes it off; with
  FAKE_ROBOT_COVER_OFF_TURN_RAD=<rad> it also comes off by itself once the
  robot has turned that much in total since it was covered. What a covered
  lidar really returns is UNVERIFIED (no recording).
- FAKE_ROBOT_CURTAIN="i j k l" (2D scan only): a curtain hangs on the side
  between cells (i, j) and (k, l). The scan sees it as a wall; the robot
  walks through it. With FAKE_ROBOT_CURTAIN_COVERS=1 it drapes over the
  lidar when the robot has passed through (taken off as above).
  /sim/curtain_passes counts the passes.
- With FAKE_ROBOT_3D=pipe, /sim/pipe_faults counts the steps in which the
  robot is over the pipe (world3d.PIPE_FLOORS) and breaks a rule of the
  crossing (owner, 2026-11-24): not in the high-step gait (the last gait
  code on /sim/simple_cmd), more than 0.15 rad off square, more than
  0.15 m off the centre line, turning faster than 0.12 rad/s, or moving
  sideways. Where the feet land is not modelled.
- std_msgs/Bool on /sim/freeze (overnight plan L3, emergency stop): true
  makes the robot sit as with the remote's stand/sit button: velocity
  commands are ignored and it stays where it is; false stands it up again.
- geometry_msgs/PoseArray on /sim/remote (overnight plan L3, manual
  teleoperation): the operator drives the robot with the remote through
  these world points, in order: turn on the spot to face the next point,
  then walk straight to it (REMOTE_SPEED_MPS, REMOTE_TURN_RPS). Our
  velocity commands are ignored until the last point is reached. Leg
  odometry reports the move; collisions are counted as for any motion.
- std_msgs/Int32MultiArray on /sim/block (overnight plan L3, navigation
  stall; 2D scan only): flat [i0, j0, i1, j1, ...] cells each get a box
  BLOCK_SIZE_M square in their middle, seen by the scan and solid; an
  empty array takes them all away (a corridor blocked, then cleared).
"""

import math
import os
import sys
from typing import Optional

from geometry_msgs.msg import Pose, Pose2D, PoseArray, Twist
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy._rclpy_pybind11 import RCLError
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import (
    CameraInfo, CompressedImage, Image, Imu, LaserScan, PointCloud2)
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Bool, Float32, Int32, Int32MultiArray
from tf2_ros import StaticTransformBroadcaster
from transfer_interfaces.msg import MotionSimpleCMD

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import arenas  # noqa: E402
import gz_world  # noqa: E402
import sim_props  # noqa: E402
from lite3_locomotion.core.tof_geometry import ToFMount, zone_rays  # noqa
import world3d  # noqa: E402

ROBOT_CLOCK_BEHIND_S = 1794393761.66      # as in the lab_walk bag
STEP_HZ = 50.0
# Each step integrates the time actually elapsed since the last one, up to
# this long: with the 3D world the step loop can fall to about 9 Hz on a
# laptop (2026-11-25), and a fixed 1/STEP_HZ step then moved the robot at
# under a fifth of the commanded speed.
MAX_STEP_S = 0.25
SCAN_HZ = 10.0
ODOM_HZ = 50.0
BODY_HEIGHT_M = gz_world.BODY_HEIGHT_M
# Body 0.57 x 0.39 m: feet for the ground pose (owner, 2026-11-20).
HALF_LENGTH_M, HALF_WIDTH_M = 0.285, 0.195
# The rear knees swing up to 0.15 m past the body (owner, 2026-11-24).
LEG_REAR_M = 0.435
SCAN_MIN_M, SCAN_MAX_M = 0.45, 12.0
SCAN_N = 720
CMD_TIMEOUT_S = 0.5
HEARTBEAT_CODE = 0x21040001
HEARTBEAT_TIMEOUT_S = 1.7      # the robot stops this long after the last one (P2 G3)
NUDGE_SPEED_MPS = 0.1
REMOTE_SPEED_MPS, REMOTE_TURN_RPS = 0.25, 0.6
BLOCK_SIZE_M = 0.8
REMOTE_AT_M, REMOTE_FACING_RAD = 0.03, 0.03
MAX_BODY_DROP_M = 0.27         # lying down: base_link about 0.05 m above the floor
COVER_RANGE_M = (0.05, 0.2)    # where a covered lidar's points lie
HIGH_STEP_CODE = 0x21010407
GAIT_CODES = (0x21010300, 0x21010307, 0x21010303, 0x21010401, 0x21010402,
              HIGH_STEP_CODE, 0x2101052A)
PIPE_MAX_YAW_RAD, PIPE_MAX_OFFSET_M = 0.15, 0.15
PIPE_MAX_TURN_RPS, PIPE_MAX_SIDE_MPS = 0.12, 0.02
CURTAIN_THICKNESS_M = 0.06
# Lidar mount, base_link -> livox_frame (bag /tf_static, spec 2.11).
LIDAR_XYZ = gz_world.LIDAR_XYZ
LIDAR_PITCH_RAD = gz_world.LIDAR_PITCH_RAD
LIDAR_RANGE_M = 8.0
LIDAR_STEP_M = 0.03
# ToF (locomotion.yaml stairs_behaviour: tof_mount_xyz, tof_mount_pitch_rad).
TOF_MOUNT = ToFMount(xyz=gz_world.TOF_XYZ, pitch=gz_world.TOF_PITCH_RAD,
                     fov=gz_world.TOF_FOV_RAD)
TOF_HZ = gz_world.TOF_HZ
TOF_RANGE_M = gz_world.TOF_RANGE_M
# Orbbec frames (driver names, docs/SPEC.md section 6). The optical frames
# are the standard camera convention (z forward, x right, y down).
CAMERA_FRAMES = ('camera_link', 'camera_color_frame',
                 'camera_color_optical_frame', 'camera_depth_frame',
                 'camera_depth_optical_frame')

# AI gait response (dead time s, time constant s) per axis vx, vy, wz.
AI_GAIT = ((0.08, 0.16), (0.08, 0.14), (0.02, 0.06))
# AI-gait odometry error, RMS per axis (forward, lateral) in m/s:
# per_mps x speed + per_radps x |wz|. Measured: 0.46 / 0.26 m/s at 0.31 m/s
# walking straight, about 1.2 m/s per axis turning at 1.1 rad/s, 0.02 m/s
# standing still.
ODOM_ERR_PER_MPS = (1.5, 0.8)
ODOM_ERR_PER_RADPS = 1.1
ODOM_ERR_TAU_S = 0.3               # correlation time of the error process
ODOM_LATERAL_BIAS = 0.35           # m/s sideways towards the turn at 1 rad/s


class FakeRobot(Node):
    """Kinematic robot on a synthetic arena."""

    def __init__(self, arena_name: str, x0: float, y0: float,
                 yaw0: float = 0.0) -> None:
        super().__init__('fake_robot')
        world = os.environ.get('FAKE_ROBOT_MAP', '')
        self._truth = arenas.from_map_yaml(world) if world else \
            arenas.render(getattr(arenas, arena_name)())
        props = gz_world.props_from_env()
        self._boxes = props.boxes if props is not None else ()
        sim_props.mark_objects(self._truth, self._boxes)
        self._occ = self._truth.data == arenas.OCC
        # A curtain: in the scan, not a collision.
        self._curtain = None                   # (x, y, ux, uy) in the world
        self._curtain_side = 0.0
        self._curtain_passes = 0
        self._curtain_covers = \
            os.environ.get('FAKE_ROBOT_CURTAIN_COVERS', '') == '1'
        self._scan_occ = self._occ
        curtain = os.environ.get('FAKE_ROBOT_CURTAIN', '').split()
        if len(curtain) == 4:
            self._add_curtain(*(int(v) for v in curtain))
            self._curtain_side = self._curtain_across(x0, y0)
        self._base_occ, self._base_scan_occ = self._occ, self._scan_occ
        self._gait_code = 0
        self._pipe_faults = 0
        self.x, self.y, self.yaw = x0, y0, yaw0
        self._cmd = Twist()
        self._cmd_t = -1e9
        self._step_t: Optional[float] = None
        # FAKE_ROBOT_HEARTBEAT=1: velocity is obeyed only while heartbeat
        # codes arrive on /sim/simple_cmd, as on the robot.
        self._need_heartbeat = \
            os.environ.get('FAKE_ROBOT_HEARTBEAT', '') == '1'
        self._heartbeat_t = -1e9
        self._collisions = 0
        self._leg_contacts = 0
        self._vx = self._vy = self._wz = 0.0
        self._gait_ai = os.environ.get('FAKE_ROBOT_GAIT', '') == 'ai'
        self._odom_ai = os.environ.get('FAKE_ROBOT_ODOM', '') == 'ai'
        self._rng = np.random.default_rng(
            int(os.environ.get('FAKE_ROBOT_SEED', '0')))
        n = int(STEP_HZ)                       # 1 s of command history
        self._hist = [[0.0] * n for _ in range(3)]
        self._act = [0.0, 0.0, 0.0]            # velocity after the gait lag
        self._odom_x, self._odom_y = x0, y0     # published (erroneous) pose
        self._err = np.zeros(2)
        mode = os.environ.get('FAKE_ROBOT_3D', '')
        self._gz = os.environ.get('FAKE_ROBOT_GZ', '') == '1'
        self._world = None
        self._tilt = (0.0, 0.0)
        self._ground_z = 0.0
        self._scan_half_fov = math.radians(float(
            os.environ.get('FAKE_ROBOT_SCAN_FOV_DEG', '360'))) / 2.0
        self._body_drop = 0.0
        self._set_body_drop(float(os.environ.get('FAKE_ROBOT_BODY_DROP',
                                                 '0')))
        self._nudge = [0.0, 0.0]               # shuffle still to do, robot frame
        self._frozen = False                   # sat down by the remote
        self._remote = []                      # world points still to drive
        self._covered = False
        self._cover_turned = 0.0               # turned since it was covered
        self._cover_off_turn = float(
            os.environ.get('FAKE_ROBOT_COVER_OFF_TURN_RAD', '0'))
        if mode:
            floors = world3d.floors_for(mode)
            self._world = world3d.HeightWorld(self._truth, floors,
                                              boxes=self._boxes)
            self._rays = world3d.lidar_rays()
            self._cloud = self.create_publisher(PointCloud2, '/livox/points',
                                                10)
            self._static = StaticTransformBroadcaster(self)
            mount = TransformStamped()
            mount.header.stamp = self.get_clock().now().to_msg()
            mount.header.frame_id = 'base_link'
            mount.child_frame_id = 'livox_frame'
            (mount.transform.translation.x, mount.transform.translation.y,
             mount.transform.translation.z) = LIDAR_XYZ
            mount.transform.rotation.y = math.sin(LIDAR_PITCH_RAD / 2)
            mount.transform.rotation.w = math.cos(LIDAR_PITCH_RAD / 2)
            self._tof_rays = zone_rays(TOF_MOUNT)
            self._tof = self.create_publisher(Image, '/mission_nav/tof', 10)
            self._update_ground()
            if self._gz:
                self._setup_gz(mount)
            else:
                self._static.sendTransform(mount)
                self.create_timer(1.0 / TOF_HZ, self._publish_tof)
        elif self._gz:
            raise RuntimeError('FAKE_ROBOT_GZ needs FAKE_ROBOT_3D')
        self.create_subscription(Twist, '/sim/cmd_vel', self._on_cmd, 10)
        self.create_subscription(MotionSimpleCMD, '/sim/simple_cmd',
                                 self._on_code, 10)
        self.create_subscription(
            Float32, '/sim/body_drop',
            lambda m: self._set_body_drop(m.data), 10)
        self.create_subscription(Pose2D, '/sim/nudge', self._on_nudge, 10)
        self.create_subscription(
            Bool, '/sim/freeze',
            lambda m: setattr(self, '_frozen', bool(m.data)), 10)
        self.create_subscription(PoseArray, '/sim/remote', self._on_remote,
                                 10)
        self.create_subscription(Int32MultiArray, '/sim/block',
                                 self._on_block, 10)
        self.create_subscription(Bool, '/sim/lidar_cover', self._on_cover,
                                 10)
        self._cover_pub = self.create_publisher(Bool, '/sim/lidar_covered',
                                                10)
        self._odom = self.create_publisher(Odometry, '/leg_odom2', 10)
        self._imu = self.create_publisher(Imu, '/imu/data', 10)
        self._scan = self.create_publisher(LaserScan, '/mission_nav/scan', 10)
        self._coll = self.create_publisher(Int32, '/sim/collisions', 10)
        self._legs = self.create_publisher(Int32, '/sim/leg_contacts', 10)
        self._pipe_pub = self.create_publisher(Int32, '/sim/pipe_faults', 10)
        self._curtain_pub = self.create_publisher(
            Int32, '/sim/curtain_passes', 10)
        self._pipes = [(ci * world3d.PITCH, cj * world3d.PITCH)
                       for ci, cj in world3d.PIPE_FLOORS] \
            if os.environ.get('FAKE_ROBOT_3D', '') == 'pipe' else []
        self._pose = self.create_publisher(Pose2D, '/sim/pose', 10)
        self.create_timer(1.0 / STEP_HZ, self._step)
        self.create_timer(1.0 / ODOM_HZ, self._publish_odom)
        self.create_timer(1.0 / SCAN_HZ, self._publish_scan)
        self.get_logger().info(f'fake robot on {arena_name} at '
                               f'({x0:.2f}, {y0:.2f})')

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _setup_gz(self, mount: TransformStamped) -> None:
        self._gz_pose = self.create_publisher(Pose, gz_world.TOPIC_POSE, 10)
        self.create_subscription(PointCloud2, gz_world.TOPIC_LIDAR + '/points',
                                 self._on_gz_cloud, 10)
        self.create_subscription(Image, gz_world.TOPIC_TOF, self._on_gz_tof,
                                 10)
        # ToF zone rays as pixels of the depth camera (x forward, y left,
        # z up; image column 0 on the left, row 0 at the top).
        f = (gz_world.TOF_PIXELS / 2) / math.tan(gz_world.TOF_FOV_RAD / 2)
        c = gz_world.TOF_PIXELS / 2
        r = self._tof_rays
        self._tof_px = np.clip(np.floor(c - f * r[:, 1] / r[:, 0]), 0,
                               gz_world.TOF_PIXELS - 1).astype(int)
        self._tof_py = np.clip(np.floor(c - f * r[:, 2] / r[:, 0]), 0,
                               gz_world.TOF_PIXELS - 1).astype(int)
        frames = [mount]
        if os.environ.get('FAKE_ROBOT_GZ_CAMERA', '') == '1':
            frames += self._camera_frames()
            self._color = self.create_publisher(
                Image, '/camera/color/image_raw', 10)
            self._color_info = self.create_publisher(
                CameraInfo, '/camera/color/camera_info', 10)
            self._depth = self.create_publisher(
                Image, '/camera/depth/image_raw', 10)
            base = gz_world.TOPIC_COLOR.rsplit('/', 1)[0]
            self.create_subscription(Image, gz_world.TOPIC_COLOR,
                                     self._on_gz_color, 10)
            self.create_subscription(CameraInfo, base + '/camera_info',
                                     self._on_gz_color_info, 10)
            self.create_subscription(Image, gz_world.TOPIC_DEPTH,
                                     self._on_gz_depth, 10)
            # The robot's front camera is taken with the compressed
            # transport by perception (its cameras.yaml).
            import cv2          # only needed with the camera
            self._cv2 = cv2
            self._color_jpeg = self.create_publisher(
                CompressedImage, '/camera/color/image_raw/compressed', 10)
        # Side cameras: images and camera info on the robot's topics. Their
        # frames are published by perception alone (docs/SPEC.md 6.3).
        self._side_pubs = {}
        for name in sorted(gz_world.side_mounts_from_env()):
            topic = gz_world.TOPIC_SIDE.format(name=name)
            self._side_pubs[name] = (
                self.create_publisher(Image, f'/cam_{name}/image_raw', 10),
                self.create_publisher(CameraInfo, f'/cam_{name}/camera_info',
                                      10))
            self.create_subscription(
                Image, topic, lambda m, n=name: self._on_gz_side(n, 0, m), 10)
            self.create_subscription(
                CameraInfo, topic.rsplit('/', 1)[0] + '/camera_info',
                lambda m, n=name: self._on_gz_side(n, 1, m), 10)
        self._static.sendTransform(frames)

    def _camera_frames(self):
        def tf(parent, child, xyz=(0.0, 0.0, 0.0), q=(0.0, 0.0, 0.0, 1.0)):
            t = TransformStamped()
            t.header.stamp = self.get_clock().now().to_msg()
            t.header.frame_id, t.child_frame_id = parent, child
            (t.transform.translation.x, t.transform.translation.y,
             t.transform.translation.z) = xyz
            (t.transform.rotation.x, t.transform.rotation.y,
             t.transform.rotation.z, t.transform.rotation.w) = q
            return t
        link, color, color_opt, depth, depth_opt = CAMERA_FRAMES
        optical = _quat(-math.pi / 2, 0.0, -math.pi / 2)
        return [tf('base_link', link, gz_world.CAMERA_XYZ,
                   _quat(0.0, gz_world.CAMERA_PITCH_RAD, 0.0)),
                tf(link, color), tf(color, color_opt, q=optical),
                tf(link, depth), tf(depth, depth_opt, q=optical)]

    def _on_gz_cloud(self, msg: PointCloud2) -> None:
        pts = xyz_from_cloud(msg)
        pts = pts[np.isfinite(pts).all(axis=1)]
        if self._covered:
            pts = self._cover_points(len(pts))
        header = msg.header
        header.stamp = self.get_clock().now().to_msg()
        header.frame_id = 'livox_frame'
        self._cloud.publish(point_cloud2.create_cloud_xyz32(header, pts))

    def _on_gz_tof(self, msg: Image) -> None:
        depth = np.frombuffer(bytes(msg.data), dtype='<f4').reshape(
            msg.height, msg.width)
        d = depth[self._tof_py, self._tof_px]
        r = d / self._tof_rays[:, 0]            # along the zone ray
        r = np.where(np.isfinite(r) & (r <= TOF_RANGE_M), r, np.nan)
        out = Image()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = 'tof_link'
        out.height = out.width = TOF_MOUNT.side
        out.encoding = '32FC1'
        out.step = 4 * TOF_MOUNT.side
        out.data = r.astype('<f4').tobytes()
        self._tof.publish(out)

    def _on_gz_color(self, msg: Image) -> None:
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = CAMERA_FRAMES[2]
        self._color.publish(msg)
        if msg.encoding == 'rgb8':
            cv2 = self._cv2
            rgb = np.frombuffer(bytes(msg.data), np.uint8).reshape(
                msg.height, msg.step)[:, :3 * msg.width].reshape(
                msg.height, msg.width, 3)
            ok, jpeg = cv2.imencode('.jpg', rgb[:, :, ::-1],
                                    [cv2.IMWRITE_JPEG_QUALITY, 90])
            if ok:
                out = CompressedImage()
                out.header = msg.header
                out.format = 'rgb8; jpeg compressed bgr8'
                out.data = jpeg.tobytes()
                self._color_jpeg.publish(out)

    def _on_gz_side(self, name: str, which: int, msg) -> None:
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = f'cam_{name}_optical_frame'
        self._side_pubs[name][which].publish(msg)

    def _on_gz_color_info(self, msg: CameraInfo) -> None:
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = CAMERA_FRAMES[2]
        self._color_info.publish(msg)

    def _on_gz_depth(self, msg: Image) -> None:
        depth = np.frombuffer(bytes(msg.data), dtype='<f4')
        mm = np.where(np.isfinite(depth), np.round(depth * 1000.0), 0)
        out = Image()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = CAMERA_FRAMES[4]
        out.height, out.width = msg.height, msg.width
        out.encoding = '16UC1'
        out.step = 2 * msg.width
        out.data = np.clip(mm, 0, 65535).astype('<u2').tobytes()
        self._depth.publish(out)

    def _update_ground(self) -> None:
        gz, roll, pitch = self._world.ground_pose(
            self.x, self.y, self.yaw, HALF_LENGTH_M, HALF_WIDTH_M)
        self._ground_z, self._tilt = gz, (roll, pitch)

    def _on_cmd(self, msg: Twist) -> None:
        self._cmd = msg
        self._cmd_t = self._now()

    def _on_code(self, msg: MotionSimpleCMD) -> None:
        if msg.cmd_code == HEARTBEAT_CODE:
            self._heartbeat_t = self._now()
        elif msg.cmd_code in GAIT_CODES:
            self._gait_code = msg.cmd_code

    def _add_curtain(self, i: int, j: int, k: int, m: int) -> None:
        """Put a curtain on the side between cells (i, j) and (k, m)."""
        p = arenas.PITCH
        cx, cy = (i + k) / 2.0 * p, (j + m) / 2.0 * p
        ux, uy = float(k - i), float(m - j)     # across the curtain
        g = self._truth
        rows, cols = np.mgrid[0:g.shape[0], 0:g.shape[1]]
        x, y = g.to_world(rows, cols)
        across = (x - cx) * ux + (y - cy) * uy
        along = -(x - cx) * uy + (y - cy) * ux
        self._scan_occ = self._occ | (
            (np.abs(across) <= CURTAIN_THICKNESS_M / 2)
            & (np.abs(along) <= p / 2))
        self._curtain = (cx, cy, ux, uy)

    def _curtain_across(self, x: float, y: float) -> float:
        cx, cy, ux, uy = self._curtain
        return (x - cx) * ux + (y - cy) * uy

    def _check_curtain(self) -> None:
        """Count a pass through the curtain; it may cover the lidar."""
        cx, cy, ux, uy = self._curtain
        along = -(self.x - cx) * uy + (self.y - cy) * ux
        side = self._curtain_across(self.x, self.y)
        # Through once the body's rear end is past it.
        if abs(along) <= arenas.PITCH / 2 and \
                side * self._curtain_side < 0 and \
                abs(side) > HALF_LENGTH_M:
            self._curtain_side = side
            self._curtain_passes += 1
            if self._curtain_covers and not self._covered:
                self._covered, self._cover_turned = True, 0.0

    def _check_pipe(self) -> None:
        """Count a step that breaks a rule of the pipe crossing."""
        for px, py in self._pipes:
            if abs(self.x - px) > HALF_LENGTH_M + world3d.PIPE_RADIUS_M or \
                    abs(self.y - py) > world3d.PITCH / 2:
                continue
            off_square = abs(math.remainder(self.yaw, math.pi))
            if self._gait_code != HIGH_STEP_CODE or \
                    off_square > PIPE_MAX_YAW_RAD or \
                    abs(self.y - py) > PIPE_MAX_OFFSET_M or \
                    abs(self._wz) > PIPE_MAX_TURN_RPS or \
                    abs(self._vy) > PIPE_MAX_SIDE_MPS:
                self._pipe_faults += 1

    def _set_body_drop(self, drop: float) -> None:
        self._body_drop = min(max(float(drop), 0.0), MAX_BODY_DROP_M)

    def _body_z(self) -> float:
        """Return the true height of base_link (leg odometry does not)."""
        return self._ground_z + BODY_HEIGHT_M - self._body_drop

    def _on_nudge(self, msg: Pose2D) -> None:
        self._nudge = [msg.x, msg.y]

    def _on_block(self, msg: Int32MultiArray) -> None:
        g = self._truth
        rows, cols = np.mgrid[0:g.shape[0], 0:g.shape[1]]
        x, y = g.to_world(rows, cols)
        boxes = np.zeros(g.shape, dtype=bool)
        cells = list(zip(msg.data[0::2], msg.data[1::2]))
        for i, j in cells:
            boxes |= (np.abs(x - i * arenas.PITCH) <= BLOCK_SIZE_M / 2) & \
                (np.abs(y - j * arenas.PITCH) <= BLOCK_SIZE_M / 2)
        self._occ = self._base_occ | boxes
        self._scan_occ = self._base_scan_occ | boxes
        self.get_logger().info(f'blocked cells: {cells}')

    def _on_remote(self, msg: PoseArray) -> None:
        self._remote = [(p.position.x, p.position.y) for p in msg.poses]

    def _remote_step(self):
        """Return the remote's body velocity towards the next point."""
        while self._remote:
            tx, ty = self._remote[0]
            dx, dy = tx - self.x, ty - self.y
            dist = math.hypot(dx, dy)
            if dist <= REMOTE_AT_M:
                self._remote.pop(0)
                continue
            err = math.remainder(math.atan2(dy, dx) - self.yaw, 2 * math.pi)
            if abs(err) > REMOTE_FACING_RAD:
                return 0.0, 0.0, math.copysign(
                    min(REMOTE_TURN_RPS, abs(err) * 5.0), err)
            # Walk on, steering out the small heading error.
            return min(REMOTE_SPEED_MPS, dist * 2.0), 0.0, err * 2.0
        return None

    def _on_cover(self, msg: Bool) -> None:
        if msg.data and not self._covered:
            self._cover_turned = 0.0
        self._covered = msg.data

    def _cover_points(self, n: int) -> np.ndarray:
        """Return n points of something lying on the lidar, lidar frame."""
        d = self._rng.standard_normal((n, 3))
        d /= np.linalg.norm(d, axis=1)[:, None]
        r = self._rng.uniform(*COVER_RANGE_M, size=(n, 1))
        return (d * r).astype(np.float32)

    def _nudge_step(self, dt: float):
        """Return this step's part of the shuffle as a body velocity."""
        left = math.hypot(*self._nudge)
        if left < 1e-6:
            return 0.0, 0.0
        step = min(left, NUDGE_SPEED_MPS * dt)
        ux, uy = self._nudge[0] / left, self._nudge[1] / left
        self._nudge = [self._nudge[0] - ux * step, self._nudge[1] - uy * step]
        return ux * step / dt, uy * step / dt

    def _footprint_hits(self, x: float, y: float, yaw: float,
                        rear_m: float = HALF_LENGTH_M) -> bool:
        s = np.linspace(-1.0, 1.0, 9)
        u, v = np.meshgrid(np.linspace(-rear_m, HALF_LENGTH_M, 11),
                           s * HALF_WIDTH_M)
        c, sn = math.cos(yaw), math.sin(yaw)
        px = x + c * u - sn * v
        py = y + sn * u + c * v
        return bool(self._truth.sample(self._occ, px.ravel(), py.ravel(),
                                       outside=True).any())

    def _step(self) -> None:
        now = self._now()
        dt = 1.0 / STEP_HZ if self._step_t is None else \
            min(MAX_STEP_S, max(1e-3, now - self._step_t))
        self._step_t = now
        if self._now() - self._cmd_t > CMD_TIMEOUT_S or (
                self._need_heartbeat and
                self._now() - self._heartbeat_t > HEARTBEAT_TIMEOUT_S):
            vx = vy = wz = 0.0
        else:
            vx, vy, wz = (self._cmd.linear.x, self._cmd.linear.y,
                          self._cmd.angular.z)
        remote = self._remote_step()
        if remote is not None:
            vx, vy, wz = remote
        if self._frozen:
            vx = vy = wz = 0.0
        if self._gait_ai:
            vx, vy, wz = self._gait_response((vx, vy, wz), dt)
        nvx, nvy = self._nudge_step(dt)
        vx, vy = vx + nvx, vy + nvy
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        nx = self.x + (c * vx - s * vy) * dt
        ny = self.y + (s * vx + c * vy) * dt
        nyaw = math.atan2(math.sin(self.yaw + wz * dt),
                          math.cos(self.yaw + wz * dt))
        if (vx or vy or wz) and self._footprint_hits(nx, ny, nyaw):
            self._collisions += 1
            self._vx = self._vy = self._wz = 0.0
        else:
            self.x, self.y, self.yaw = nx, ny, nyaw
            self._vx, self._vy, self._wz = vx, vy, wz
            if (vx or vy or wz) and self._footprint_hits(nx, ny, nyaw,
                                                         LEG_REAR_M):
                self._leg_contacts += 1
            if self._covered:
                self._cover_turned += abs(wz) * dt
                if 0.0 < self._cover_off_turn <= self._cover_turned:
                    self._covered = False
        self._cover_pub.publish(Bool(data=self._covered))
        self._integrate_odom(dt)
        if self._world is not None:
            self._update_ground()
        if self._gz:
            p = Pose()
            p.position.x, p.position.y = self.x, self.y
            p.position.z = self._body_z()
            (p.orientation.x, p.orientation.y, p.orientation.z,
             p.orientation.w) = _quat(*self._tilt, self.yaw)
            self._gz_pose.publish(p)
        if self._curtain is not None:
            self._check_curtain()
        if self._pipes:
            self._check_pipe()
        self._coll.publish(Int32(data=self._collisions))
        self._legs.publish(Int32(data=self._leg_contacts))
        self._pipe_pub.publish(Int32(data=self._pipe_faults))
        self._curtain_pub.publish(Int32(data=self._curtain_passes))
        self._pose.publish(Pose2D(x=self.x, y=self.y, theta=self.yaw))

    def _gait_response(self, cmd, dt):
        out = []
        for k, ((dead, tau), u) in enumerate(zip(AI_GAIT, cmd)):
            hist = self._hist[k]
            hist.append(u)
            del hist[0]
            delayed = hist[-1 - min(len(hist) - 1, int(round(dead / dt)))]
            self._act[k] += (delayed - self._act[k]) * dt / (tau + dt)
            out.append(self._act[k])
        return tuple(out)

    def _integrate_odom(self, dt):
        if not self._odom_ai:
            self._odom_x, self._odom_y = self.x, self.y   # perfect odometry
            return
        speed = math.hypot(self._vx, self._vy)
        sigma = np.array(ODOM_ERR_PER_MPS) * speed + \
            ODOM_ERR_PER_RADPS * abs(self._wz)
        a = dt / ODOM_ERR_TAU_S
        # Ornstein-Uhlenbeck process: stationary std sigma per axis.
        self._err += -a * self._err + sigma * math.sqrt(2 * a) * \
            self._rng.standard_normal(2)
        bias = ODOM_LATERAL_BIAS * max(-1.0, min(1.0, self._wz))
        vx = self._vx + self._err[0]
        vy = self._vy + self._err[1] + bias
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        self._odom_x += (c * vx - s * vy) * dt
        self._odom_y += (s * vx + c * vy) * dt

    def _robot_stamp(self):
        t = self._now() - ROBOT_CLOCK_BEHIND_S
        sec = int(t)
        return sec, int((t - sec) * 1e9)

    def _publish_odom(self) -> None:
        sec, nsec = self._robot_stamp()
        qz, qw = math.sin(self.yaw / 2), math.cos(self.yaw / 2)
        o = Odometry()
        o.header.stamp.sec, o.header.stamp.nanosec = sec, nsec
        o.pose.pose.position.x = self._odom_x
        o.pose.pose.position.y = self._odom_y
        o.pose.pose.position.z = BODY_HEIGHT_M
        o.pose.pose.orientation.z, o.pose.pose.orientation.w = qz, qw
        o.twist.twist.linear.x, o.twist.twist.linear.y = self._vx, self._vy
        o.twist.twist.angular.z = self._wz
        self._odom.publish(o)
        imu = Imu()
        imu.header.stamp.sec, imu.header.stamp.nanosec = sec, nsec
        imu.header.frame_id = 'base_link'
        roll, pitch = self._tilt
        (imu.orientation.x, imu.orientation.y, imu.orientation.z,
         imu.orientation.w) = _quat(roll, pitch, self.yaw)
        imu.linear_acceleration.z = 9.81
        self._imu.publish(imu)

    def _publish_scan(self) -> None:
        if self._world is not None:
            if not self._gz:
                self._publish_cloud()
            return
        g = self._truth
        step = g.resolution / 2.0
        ranges = np.arange(SCAN_MIN_M, SCAN_MAX_M, step)
        angles = -math.pi + np.arange(SCAN_N) * (2 * math.pi / SCAN_N)
        a = angles + self.yaw
        px = self.x + np.outer(np.cos(a), ranges)
        py = self.y + np.outer(np.sin(a), ranges)
        hit = g.sample(self._scan_occ, px, py, outside=False)
        first = np.where(hit.any(axis=1), hit.argmax(axis=1), -1)
        out = np.where(first >= 0, ranges[np.maximum(first, 0)], np.inf)
        out = np.where(np.abs(angles) <= self._scan_half_fov, out, np.inf)
        if self._covered:
            out = np.full_like(out, np.inf)
        msg = LaserScan()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_footprint'
        msg.angle_min = float(angles[0])
        msg.angle_increment = float(2 * math.pi / SCAN_N)
        msg.angle_max = float(angles[-1])
        msg.scan_time = 1.0 / SCAN_HZ
        msg.range_min, msg.range_max = SCAN_MIN_M, SCAN_MAX_M
        msg.ranges = [float(r) for r in out]
        self._scan.publish(msg)

    def _publish_cloud(self) -> None:
        w = self._world
        body = _rot(*self._tilt, self.yaw)
        base = np.array([self.x, self.y, self._body_z()])
        origin = base + body @ np.array(LIDAR_XYZ)
        lidar = body @ _rot(0.0, LIDAR_PITCH_RAD, 0.0)
        ranges = w.cast(origin, self._rays @ lidar.T, LIDAR_RANGE_M,
                        LIDAR_STEP_M)
        ok = np.isfinite(ranges)
        pts = (self._rays[ok] * ranges[ok, None]).astype(np.float32)
        if self._covered:
            pts = self._cover_points(len(self._rays))
        header = LaserScan().header
        header.stamp = self.get_clock().now().to_msg()
        header.frame_id = 'livox_frame'
        self._cloud.publish(point_cloud2.create_cloud_xyz32(header, pts))

    def _publish_tof(self) -> None:
        w = self._world
        body = _rot(*self._tilt, self.yaw)
        base = np.array([self.x, self.y, self._body_z()])
        origin = base + body @ np.array(TOF_MOUNT.xyz)
        sensor = body @ _rot(0.0, TOF_MOUNT.pitch, 0.0)
        ranges = w.cast(origin, self._tof_rays @ sensor.T, TOF_RANGE_M, 0.01)
        ranges = np.where(np.isfinite(ranges), ranges, np.nan)
        msg = Image()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'tof_link'
        msg.height = msg.width = TOF_MOUNT.side
        msg.encoding = '32FC1'
        msg.step = 4 * TOF_MOUNT.side
        msg.data = ranges.astype('<f4').tobytes()
        self._tof.publish(msg)


def xyz_from_cloud(msg: PointCloud2) -> np.ndarray:
    """Return the float32 x, y, z of every point, (n, 3), any other fields."""
    off = {f.name: f.offset for f in msg.fields}
    dtype = np.dtype({'names': ['x', 'y', 'z'],
                      'formats': ['<f4'] * 3,
                      'offsets': [off['x'], off['y'], off['z']],
                      'itemsize': msg.point_step})
    n = msg.width * msg.height
    rec = np.frombuffer(bytes(msg.data), dtype=dtype, count=n)
    return np.column_stack([rec['x'], rec['y'], rec['z']])


def _rot(roll: float, pitch: float, yaw: float) -> np.ndarray:
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    return rz @ ry @ rx


def _quat(roll: float, pitch: float, yaw: float):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


def main() -> None:
    """Run the fake robot."""
    name = sys.argv[1] if len(sys.argv) > 1 else 'arena_a'
    x0 = float(sys.argv[2]) if len(sys.argv) > 2 else 0.0
    y0 = float(sys.argv[3]) if len(sys.argv) > 3 else 0.0
    yaw0 = float(sys.argv[4]) if len(sys.argv) > 4 else 0.0
    rclpy.init(args=[a for a in sys.argv if a.startswith('--')] or None)
    node = FakeRobot(name, x0, y0, yaw0)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RCLError:
        # A message arriving during shutdown (publisher context already
        # invalid); anything else is a real error.
        if rclpy.ok():
            raise
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
