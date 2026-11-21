#!/usr/bin/env python3
"""
Scan-to-scan 2D lidar odometry from a bag, to check leg odometry.

Usage:
    python3 lidar_odom.py <bag_dir> <signals.npz> <out.npz> [--every N]

Each /livox/points frame is levelled with the IMU roll/pitch from
<signals.npz> (bag_extract.py), cut to a height band above the floor and
matched to the previous frame by point-to-point ICP, seeded with the IMU yaw
change. The poses are chained into a trajectory in the frame of the first
scan. Output arrays: t, x, y, yaw, residual (median match distance, m),
inliers. Drift grows over time; use it for short-term motion (velocities,
displacements over seconds), not as a map.

The lidar mount (base_link -> livox_frame, from /tf_static, spec 2.11) and
the base height above the floor are constants below.
"""

import argparse
import math
import sys

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from scipy.spatial import cKDTree
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2 as pc2

LIDAR_PITCH_RAD = 2 * math.asin(0.131)      # /tf_static quaternion y
LIDAR_XYZ = np.array([0.187, 0.0, 0.125])
BASE_HEIGHT_M = 0.30                         # leg odometry z, standing
BAND_M = (0.20, 0.45)                        # height band above the floor
RANGE_M = (0.45, 8.0)
ICP_ITERS = 40
TRIM_PERCENTILE = 85


def _rot_y(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def _rot_x(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


R_BASE_LIDAR = _rot_y(LIDAR_PITCH_RAD)


def level_slice(xyz: np.ndarray, roll: float, pitch: float) -> np.ndarray:
    """Return 2D points (base_footprint, levelled) in the height band."""
    base = xyz @ R_BASE_LIDAR.T + LIDAR_XYZ
    lvl = base @ (_rot_y(pitch) @ _rot_x(roll)).T
    z = lvl[:, 2] + BASE_HEIGHT_M
    r = np.hypot(lvl[:, 0], lvl[:, 1])
    k = (z > BAND_M[0]) & (z < BAND_M[1]) & (r > RANGE_M[0]) & (r < RANGE_M[1])
    return lvl[k, :2]


def icp(src: np.ndarray, dst: np.ndarray, th0: float):
    """Find (th, tx, ty) mapping src into dst; return it with fit stats."""
    tree = cKDTree(dst)
    th, t = th0, np.zeros(2)
    dist = np.array([np.inf])
    k = np.zeros(0, bool)
    for _ in range(ICP_ITERS):
        c, s = math.cos(th), math.sin(th)
        p = src @ np.array([[c, s], [-s, c]]) + t
        dist, idx = tree.query(p)
        k = dist <= np.percentile(dist, TRIM_PERCENTILE)
        a, b = p[k], dst[idx[k]]
        ma, mb = a.mean(0), b.mean(0)
        u, _, vt = np.linalg.svd((a - ma).T @ (b - mb))
        r = vt.T @ u.T
        if np.linalg.det(r) < 0:
            vt[1] *= -1
            r = vt.T @ u.T
        dth = math.atan2(r[1, 0], r[0, 0])
        dt = mb - ma @ r.T
        th += dth
        t = t @ r.T + dt
        if abs(dth) < 1e-5 and np.hypot(*dt) < 1e-4:
            break
    return th, t[0], t[1], float(np.median(dist)), int(k.sum())


def run(bag: str, sig: dict, every: int):
    """Return trajectory arrays."""
    imu = sig['imu']
    yaw_imu = np.unwrap(imu[:, 3])
    reader = rosbag2_py.SequentialReader()
    meta = rosbag2_py.Info().read_metadata(bag, '')
    reader.open(rosbag2_py.StorageOptions(uri=bag,
                                          storage_id=meta.storage_identifier),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    reader.set_filter(rosbag2_py.StorageFilter(topics=['/livox/points']))
    out = []
    prev = None
    pose = np.zeros(3)                 # x, y, yaw in the first scan's frame
    n = 0
    while reader.has_next():
        _, data, tn = reader.read_next()
        n += 1
        if (n - 1) % every:
            continue
        t = tn * 1e-9
        msg = deserialize_message(data, PointCloud2)
        xyz = np.array([[p[0], p[1], p[2]] for p in pc2.read_points(
            msg, ('x', 'y', 'z'), skip_nans=True)])
        roll = float(np.interp(t, imu[:, 0], imu[:, 1]))
        pitch = float(np.interp(t, imu[:, 0], imu[:, 2]))
        pts = level_slice(xyz, roll, pitch)
        yaw_now = float(np.interp(t, imu[:, 0], yaw_imu))
        if prev is None or len(pts) < 50:
            res, inl = float('nan'), len(pts)
        else:
            th, tx, ty, res, inl = icp(pts, prev[1], yaw_now - prev[2])
            c, s = math.cos(pose[2]), math.sin(pose[2])
            pose = np.array([pose[0] + c * tx - s * ty,
                             pose[1] + s * tx + c * ty, pose[2] + th])
        out.append((t, *pose, res, inl))
        if len(pts) >= 50:
            prev = (t, pts, yaw_now)
    return np.asarray(out)


def main() -> int:
    """Compute and save the lidar trajectory."""
    ap = argparse.ArgumentParser()
    ap.add_argument('bag')
    ap.add_argument('signals')
    ap.add_argument('out')
    ap.add_argument('--every', type=int, default=1,
                    help='use every Nth lidar frame (default 1)')
    a = ap.parse_args()
    traj = run(a.bag, np.load(a.signals), a.every)
    np.savez_compressed(a.out, t=traj[:, 0], x=traj[:, 1], y=traj[:, 2],
                        yaw=traj[:, 3], residual=traj[:, 4],
                        inliers=traj[:, 5])
    step = np.hypot(np.diff(traj[:, 1]), np.diff(traj[:, 2]))
    print(f'{len(traj)} frames; lidar path {step.sum():.2f} m; median '
          f'residual {np.nanmedian(traj[:, 4]):.3f} m')
    return 0


if __name__ == '__main__':
    sys.exit(main())
