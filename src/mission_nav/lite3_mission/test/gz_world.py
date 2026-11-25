"""
Gazebo (Fortress) world for the simulation, from the fake robot's world.

Not collected by pytest. The 2.5D height world (world3d.HeightWorld: walls,
terrain, stairs) becomes one static mesh (OBJ: a top face per run of equal
height pixels, side faces where the height steps), so Gazebo renders the
same geometry the fake robot stands on. The robot is a kinematic model
moved by the lite3_sim KinematicPose plugin to the fake robot's true pose;
it carries the sensors at the mounts the fake robot uses:

- lidar: gpu_lidar on the Livox mount, 360 degrees by -7 to +52 degrees
  (Mid-360 published field of view, docs/SPEC.md section 4) as a regular
  720 x 40 grid. The real scan pattern is non-repetitive (UNVERIFIED
  effect on the slice density);
- ToF: a 64 x 64 depth camera with the ToF field of view on the ToF mount;
  the fake robot samples it along the zone rays (tof_geometry.zone_rays);
- front camera (optional): colour 640 x 480, 69.6 degrees horizontal, and
  depth 640 x 480, 81 degrees, on the Orbbec mount from the robot's
  /tf_static: (0.2523, -0.0005, 0.0741) m, pitch 20.0 degrees (quaternion
  y 0.1736; read from bag walk_cells__2026-11-20, 2026-11-23);
- side cameras (optional): colour 1280 x 720, 96 degrees horizontal, at
  the mounts of a side-camera mount file in perception's format (its
  config/calibration/extrinsics.yaml: xyz and fixed-axis roll, pitch, yaw
  of a frame with x along the lens axis, in base_link). Ideal pinhole
  images: the real lenses' distortion is not modelled.

Run as a script to write a world for viewing:
    python3 gz_world.py <out dir> [--map <map.yaml>] [--floors lab|flat]
        [--arena arena_lab] [--camera] [--props <props.yaml>]
        [--side-cameras <extrinsics.yaml>]
"""

import argparse
import math
import os
import sys
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np
import yaml

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import arenas  # noqa: E402
import sim_props  # noqa: E402
import world3d  # noqa: E402

# Mounts and sensor settings shared with fake_robot.py (which imports them).
BODY_HEIGHT_M = 0.32
LIDAR_XYZ = (0.187, 0.0, 0.125)
LIDAR_PITCH_RAD = 2 * math.asin(0.131)
LIDAR_H_SAMPLES, LIDAR_V_SAMPLES = 720, 40
LIDAR_V_MIN_DEG, LIDAR_V_MAX_DEG = -7.0, 52.0
LIDAR_MIN_M, LIDAR_MAX_M = 0.1, 20.0
LIDAR_HZ = 10.0
TOF_XYZ = (0.30, 0.0, -0.05)
TOF_PITCH_RAD = 0.70
TOF_FOV_RAD = math.radians(60.0)
TOF_PIXELS = 64
TOF_RANGE_M = 3.5
TOF_HZ = 15.0
CAMERA_XYZ = (0.252, -0.001, 0.074)
CAMERA_PITCH_RAD = math.radians(20.0)
CAMERA_W, CAMERA_H = 640, 480
CAMERA_HFOV_RAD = math.radians(69.6)
DEPTH_HFOV_RAD = math.radians(81.0)
CAMERA_HZ = 10.0
SIDE_W, SIDE_H = 1280, 720
SIDE_HFOV_RAD = math.radians(96.0)
SIDE_HZ = 3.0                       # perception's detector rate for them

TOPIC_POSE = '/sim/gz/pose_cmd'
TOPIC_LIDAR = '/sim/gz/lidar'
TOPIC_TOF = '/sim/gz/tof/image'
TOPIC_COLOR = '/sim/gz/color/image'
TOPIC_DEPTH = '/sim/gz/depth/image'
TOPIC_SIDE = '/sim/gz/cam_{name}/image'     # name: left, right
WALL_RGB = '0.78 0.62 0.42'                 # the lab's OSB boards
WORLD_NAME = 'lite3_sim'


def _quad(verts: List, faces: List, corners: Sequence, normal: Tuple) -> None:
    """Add a quad as two triangles wound counter-clockwise about `normal`."""
    p = [np.asarray(c, dtype=float) for c in corners]
    if np.dot(np.cross(p[1] - p[0], p[2] - p[0]), normal) < 0:
        p = p[::-1]
    base = len(verts) + 1
    verts.extend(p)
    n = {(1, 0, 0): 1, (-1, 0, 0): 2, (0, 1, 0): 3, (0, -1, 0): 4,
         (0, 0, 1): 5}[tuple(int(v) for v in normal)]
    faces.append((base, base + 1, base + 2, n))
    faces.append((base, base + 2, base + 3, n))


def _runs(values: np.ndarray):
    """Yield (start, end, value) for runs of equal values."""
    n = len(values)
    start = 0
    for k in range(1, n + 1):
        if k == n or values[k] != values[start]:
            yield start, k, values[start]
            start = k


def height_mesh(h: np.ndarray, res: float, ox: float, oy: float
                ) -> Tuple[List, List]:
    """
    Return (vertices, faces) of the surface of a height grid.

    h[row, col] is the height of the pixel at x = ox + col * res,
    y = oy + row * res (heights above 0 only; the floor is separate).
    """
    verts: List = []
    faces: List = []
    rows, cols = h.shape
    for r in range(rows):
        y0, y1 = oy + r * res, oy + (r + 1) * res
        for c0, c1, v in _runs(h[r]):
            if v > 0:
                x0, x1 = ox + c0 * res, ox + c1 * res
                _quad(verts, faces, [(x0, y0, v), (x1, y0, v), (x1, y1, v),
                                     (x0, y1, v)], (0, 0, 1))
    hp = np.pad(h, 1)
    # Faces between columns c-1 and c (x = ox + c * res), merged along y.
    for c in range(cols + 1):
        x = ox + c * res
        left, right = hp[1:-1, c], hp[1:-1, c + 1]
        pairs = np.stack([left, right], axis=1)
        for r0, r1, (a, b) in _runs_pairs(pairs):
            if a != b:
                y0, y1 = oy + r0 * res, oy + r1 * res
                lo, hi = min(a, b), max(a, b)
                normal = (1, 0, 0) if a > b else (-1, 0, 0)
                _quad(verts, faces, [(x, y0, lo), (x, y1, lo), (x, y1, hi),
                                     (x, y0, hi)], normal)
    # Faces between rows r-1 and r (y = oy + r * res), merged along x.
    for r in range(rows + 1):
        y = oy + r * res
        below, above = hp[r, 1:-1], hp[r + 1, 1:-1]
        pairs = np.stack([below, above], axis=1)
        for c0, c1, (a, b) in _runs_pairs(pairs):
            if a != b:
                x0, x1 = ox + c0 * res, ox + c1 * res
                lo, hi = min(a, b), max(a, b)
                normal = (0, 1, 0) if a > b else (0, -1, 0)
                _quad(verts, faces, [(x0, y, lo), (x1, y, lo), (x1, y, hi),
                                     (x0, y, hi)], normal)
    return verts, faces


def _runs_pairs(pairs: np.ndarray):
    """Yield (start, end, (a, b)) for runs of equal rows of an (n, 2) array."""
    n = len(pairs)
    start = 0
    for k in range(1, n + 1):
        if k == n or (pairs[k] != pairs[start]).any():
            yield start, k, (float(pairs[start, 0]), float(pairs[start, 1]))
            start = k


def write_obj(path: str, verts: List, faces: List) -> None:
    """Write vertices and triangles (with face normals) as OBJ."""
    with open(path, 'w') as f:
        f.write('# lite3_sim arena\n')
        for v in verts:
            f.write(f'v {v[0]:.4f} {v[1]:.4f} {v[2]:.4f}\n')
        f.write('vn 1 0 0\nvn -1 0 0\nvn 0 1 0\nvn 0 -1 0\nvn 0 0 1\n')
        for a, b, c, n in faces:
            f.write(f'f {a}//{n} {b}//{n} {c}//{n}\n')


def _pose(xyz: Sequence[float], pitch: float = 0.0) -> str:
    return f'{xyz[0]} {xyz[1]} {xyz[2]} 0 {pitch} 0'


def side_mounts(path: str) -> Dict[str, Tuple[Tuple, Tuple]]:
    """
    Return {camera name: (xyz, roll-pitch-yaw in radians)} from a mount file.

    The file is in perception's format (extrinsics.yaml): cameras.<name>
    with xyz and rpy_deg of the mount frame (x along the lens axis, y left,
    z up) in base_link; cameras marked measured: false are left out.
    """
    with open(path) as f:
        doc = yaml.safe_load(f)
    return {name: (tuple(float(v) for v in cam['xyz']),
                   tuple(math.radians(float(v)) for v in cam['rpy_deg']))
            for name, cam in doc['cameras'].items()
            if cam.get('measured', True)}


def side_mounts_from_env(env: Optional[Dict[str, str]] = None):
    """Return the mounts named by FAKE_ROBOT_SIDE_CAMERAS, or {}."""
    env = os.environ if env is None else env
    path = env.get('FAKE_ROBOT_SIDE_CAMERAS', '')
    return side_mounts(path) if path else {}


def _side_sensors(mounts) -> str:
    out = ''
    for name, (xyz, rpy) in sorted(mounts.items()):
        out += f"""
      <sensor name="cam_{name}" type="camera">
        <pose>{xyz[0]} {xyz[1]} {xyz[2]} {rpy[0]} {rpy[1]} {rpy[2]}</pose>
        <topic>{TOPIC_SIDE.format(name=name)}</topic>
        <update_rate>{SIDE_HZ}</update_rate>
        <always_on>1</always_on>
        <camera>
          <horizontal_fov>{SIDE_HFOV_RAD}</horizontal_fov>
          <image><width>{SIDE_W}</width><height>{SIDE_H}</height>
            <format>R8G8B8</format></image>
          <clip><near>0.05</near><far>20</far></clip>
        </camera>
      </sensor>"""
    return out


def robot_sdf(x0: float, y0: float, z0: float, camera: bool,
              side=None) -> str:
    """Return the robot model: body, sensors, KinematicPose plugin."""
    v_min, v_max = math.radians(LIDAR_V_MIN_DEG), math.radians(LIDAR_V_MAX_DEG)
    cam = ''
    if camera:
        cam = f"""
      <sensor name="front_color" type="camera">
        <pose>{_pose(CAMERA_XYZ, CAMERA_PITCH_RAD)}</pose>
        <topic>{TOPIC_COLOR}</topic>
        <update_rate>{CAMERA_HZ}</update_rate>
        <always_on>1</always_on>
        <camera>
          <horizontal_fov>{CAMERA_HFOV_RAD}</horizontal_fov>
          <image><width>{CAMERA_W}</width><height>{CAMERA_H}</height>
            <format>R8G8B8</format></image>
          <clip><near>0.05</near><far>20</far></clip>
        </camera>
      </sensor>
      <sensor name="front_depth" type="depth_camera">
        <pose>{_pose(CAMERA_XYZ, CAMERA_PITCH_RAD)}</pose>
        <topic>{TOPIC_DEPTH}</topic>
        <update_rate>{CAMERA_HZ}</update_rate>
        <always_on>1</always_on>
        <camera>
          <horizontal_fov>{DEPTH_HFOV_RAD}</horizontal_fov>
          <image><width>{CAMERA_W}</width><height>{CAMERA_H}</height>
            <format>R_FLOAT32</format></image>
          <clip><near>0.15</near><far>10</far></clip>
        </camera>
      </sensor>"""
    return f"""
  <model name="lite3">
    <pose>{x0} {y0} {z0} 0 0 0</pose>
    <link name="base_link">
      <visual name="body">
        <geometry><box><size>0.50 0.22 0.14</size></box></geometry>
        <material><diffuse>0.15 0.15 0.15 1</diffuse>
          <ambient>0.15 0.15 0.15 1</ambient></material>
      </visual>
      <sensor name="lidar" type="gpu_lidar">
        <pose>{_pose(LIDAR_XYZ, LIDAR_PITCH_RAD)}</pose>
        <topic>{TOPIC_LIDAR}</topic>
        <update_rate>{LIDAR_HZ}</update_rate>
        <always_on>1</always_on>
        <ray>
          <scan>
            <horizontal><samples>{LIDAR_H_SAMPLES}</samples>
              <min_angle>{-math.pi}</min_angle>
              <max_angle>{math.pi * (1 - 2 / LIDAR_H_SAMPLES)}</max_angle>
            </horizontal>
            <vertical><samples>{LIDAR_V_SAMPLES}</samples>
              <min_angle>{v_min}</min_angle><max_angle>{v_max}</max_angle>
            </vertical>
          </scan>
          <range><min>{LIDAR_MIN_M}</min><max>{LIDAR_MAX_M}</max></range>
        </ray>
      </sensor>
      <sensor name="tof" type="depth_camera">
        <pose>{_pose(TOF_XYZ, TOF_PITCH_RAD)}</pose>
        <topic>{TOPIC_TOF}</topic>
        <update_rate>{TOF_HZ}</update_rate>
        <always_on>1</always_on>
        <camera>
          <horizontal_fov>{TOF_FOV_RAD}</horizontal_fov>
          <image><width>{TOF_PIXELS}</width><height>{TOF_PIXELS}</height>
            <format>R_FLOAT32</format></image>
          <clip><near>0.02</near><far>{TOF_RANGE_M}</far></clip>
        </camera>
      </sensor>{cam}{_side_sensors(side or {})}
    </link>
    <plugin filename="lite3_kinematic_pose" name="lite3_sim::KinematicPose">
      <topic>{TOPIC_POSE}</topic>
    </plugin>
  </model>"""


def _mesh_model(name: str, path: str, rgb: str) -> str:
    return f"""
  <model name="{name}">
    <static>true</static>
    <link name="link">
      <visual name="v">
        <geometry><mesh><uri>file://{path}</uri></mesh></geometry>
        <material><diffuse>{rgb} 1</diffuse><ambient>{rgb} 1</ambient>
        </material>
      </visual>
    </link>
  </model>"""


def world_sdf(meshes: Sequence[Tuple[str, str, str]], x0: float, y0: float,
              z0: float, camera: bool, extra: str = '', side=None) -> str:
    """Return the world: sensors system, light, floor, meshes, robot."""
    models = ''.join(_mesh_model(*m) for m in meshes)
    return f"""<?xml version="1.0"?>
<sdf version="1.8">
<world name="{WORLD_NAME}">
  <plugin filename="ignition-gazebo-sensors-system"
          name="ignition::gazebo::systems::Sensors">
    <render_engine>ogre2</render_engine>
  </plugin>
  <plugin filename="ignition-gazebo-scene-broadcaster-system"
          name="ignition::gazebo::systems::SceneBroadcaster"/>
  <scene>
    <ambient>0.8 0.8 0.8 1</ambient>
    <background>0.7 0.8 0.9 1</background>
    <shadows>false</shadows>
  </scene>
  <light type="directional" name="sun">
    <pose>0 0 10 0 0 0</pose>
    <diffuse>0.9 0.9 0.9 1</diffuse>
    <direction>-0.4 0.2 -1</direction>
    <cast_shadows>false</cast_shadows>
  </light>
  <light type="directional" name="fill">
    <diffuse>0.5 0.5 0.5 1</diffuse>
    <direction>0.5 -0.6 -0.4</direction>
    <cast_shadows>false</cast_shadows>
  </light>
  <model name="floor">
    <static>true</static>
    <link name="link">
      <visual name="v">
        <pose>0 0 -0.005 0 0 0</pose>
        <geometry><box><size>60 60 0.01</size></box></geometry>
        <material><diffuse>0.55 0.5 0.45 1</diffuse>
          <ambient>0.55 0.5 0.45 1</ambient></material>
      </visual>
    </link>
  </model>{models}{extra}{robot_sdf(x0, y0, z0, camera, side)}
</world>
</sdf>
"""


def write_world(out_dir: str, world: 'world3d.HeightWorld', x0: float = 0.0,
                y0: float = 0.0, camera: bool = False,
                props: Optional['sim_props.Props'] = None,
                side=None, wall_rgb: str = WALL_RGB) -> str:
    """
    Write the meshes and world.sdf into out_dir; return the SDF path.

    Walls and floor features (terrain, stairs) are separate meshes so they
    differ in colour for the camera: walls like the lab's OSB boards,
    features like the aluminium stairs (lab photos). Props (sim_props) are
    textured models; their floor boxes are left out of the meshes. side:
    side-camera mounts (side_mounts), or None for no side cameras.
    wall_rgb: the walls' colour ("r g b", 0 to 1); the test arena's panels
    are dark grey (owner's photos, 2026-11-25).
    """
    os.makedirs(out_dir, exist_ok=True)
    h_all = np.where(world.box_mask, 0.0, world.h)
    walls = h_all >= world3d.WALL_HEIGHT_M
    meshes = []
    for name, h, rgb in (('walls', np.where(walls, h_all, 0.0), wall_rgb),
                         ('features', np.where(walls, 0.0, h_all),
                          '0.62 0.64 0.68')):
        verts, faces = height_mesh(h, world.res, world.ox, world.oy)
        path = os.path.abspath(os.path.join(out_dir, name + '.obj'))
        write_obj(path, verts, faces)
        meshes.append((name, path, rgb))
    gz, _, _ = world.ground_pose(x0, y0, 0.0, 0.285, 0.195)
    sdf = os.path.join(out_dir, 'world.sdf')
    extra = ''
    if props is not None:
        extra = sim_props.sdf(sim_props.place_prints(world, props.prints),
                              props.boxes)
    with open(sdf, 'w') as f:
        f.write(world_sdf(meshes, x0, y0, gz + BODY_HEIGHT_M, camera, extra,
                          side))
    return sdf


def world_from_env(arena_name: str, env: Optional[Dict[str, str]] = None
                   ) -> 'world3d.HeightWorld':
    """Build the height world as fake_robot.py does from its environment."""
    env = os.environ if env is None else env
    path = env.get('FAKE_ROBOT_MAP', '')
    truth = arenas.from_map_yaml(path) if path else \
        arenas.render(getattr(arenas, arena_name)())
    boxes = ()
    props = props_from_env(env)
    if props is not None:
        boxes = props.boxes
        sim_props.mark_objects(truth, boxes)
    floors = world3d.floors_for(env.get('FAKE_ROBOT_3D', ''))
    return world3d.HeightWorld(truth, floors, boxes=boxes)


def props_from_env(env: Optional[Dict[str, str]] = None
                   ) -> Optional['sim_props.Props']:
    """Return the props named by FAKE_ROBOT_PROPS, or None."""
    env = os.environ if env is None else env
    path = env.get('FAKE_ROBOT_PROPS', '')
    return sim_props.load(path) if path else None


def bridge_args(camera: bool, side=None) -> List[str]:
    """Return ros_gz_bridge parameter_bridge topic arguments."""
    args = [f'{TOPIC_POSE}@geometry_msgs/msg/Pose]ignition.msgs.Pose',
            f'{TOPIC_LIDAR}/points@sensor_msgs/msg/PointCloud2'
            '[ignition.msgs.PointCloudPacked',
            f'{TOPIC_TOF}@sensor_msgs/msg/Image[ignition.msgs.Image']
    if camera:
        info = TOPIC_COLOR.rsplit('/', 1)[0] + '/camera_info'
        args += [f'{TOPIC_COLOR}@sensor_msgs/msg/Image[ignition.msgs.Image',
                 f'{info}@sensor_msgs/msg/CameraInfo'
                 '[ignition.msgs.CameraInfo',
                 f'{TOPIC_DEPTH}@sensor_msgs/msg/Image[ignition.msgs.Image']
    for name in sorted(side or {}):
        topic = TOPIC_SIDE.format(name=name)
        info = topic.rsplit('/', 1)[0] + '/camera_info'
        args += [f'{topic}@sensor_msgs/msg/Image[ignition.msgs.Image',
                 f'{info}@sensor_msgs/msg/CameraInfo'
                 '[ignition.msgs.CameraInfo']
    return args


def gz_env(plugin_dir: str, partition: str,
           gpu: Optional[bool] = None) -> Dict[str, str]:
    """
    Return the environment for the Gazebo server and the bridge.

    Rendering is software (Mesa llvmpipe) by default: correct, and real time
    with all sensors on this desktop. gpu=True (default from LITE3_SIM_GPU=1)
    uses the WSL GPU driver (d3d12) with a GL version override, without
    which ogre2 aborts in GL3PlusTextureGpu::copyTo; with it the depth test
    is wrong at close range (a 0.15 m sheet 0.2 m from the camera is hidden
    by the floor behind it; seen 2026-11-22), so use it only where nothing
    is close to the cameras. Transport stays on loopback in its own
    partition, so parallel runs and other machines do not mix.
    """
    if gpu is None:
        gpu = os.environ.get('LITE3_SIM_GPU', '') == '1'
    env = {'IGN_GAZEBO_SYSTEM_PLUGIN_PATH': plugin_dir,
           'IGN_PARTITION': partition, 'IGN_IP': '127.0.0.1'}
    if gpu:
        env.update({'MESA_GL_VERSION_OVERRIDE': '4.5',
                    'MESA_GLSL_VERSION_OVERRIDE': '450'})
    else:
        env.update({'LIBGL_ALWAYS_SOFTWARE': '1',
                    'GALLIUM_DRIVER': 'llvmpipe'})
    return env


def main() -> int:
    """Write a world for viewing."""
    ap = argparse.ArgumentParser()
    ap.add_argument('out')
    ap.add_argument('--map', default='')
    ap.add_argument('--floors', default='lab')
    ap.add_argument('--arena', default='arena_lab')
    ap.add_argument('--camera', action='store_true')
    ap.add_argument('--props', default='')
    ap.add_argument('--side-cameras', default='',
                    help='mount file in perception\'s extrinsics format')
    a = ap.parse_args()
    if a.map:
        os.environ['FAKE_ROBOT_MAP'] = a.map
    if a.props:
        os.environ['FAKE_ROBOT_PROPS'] = a.props
    os.environ['FAKE_ROBOT_3D'] = a.floors
    sdf = write_world(a.out, world_from_env(a.arena), camera=a.camera,
                      props=props_from_env(),
                      side=side_mounts(a.side_cameras) if a.side_cameras
                      else None)
    print(sdf)
    return 0


if __name__ == '__main__':
    sys.exit(main())
