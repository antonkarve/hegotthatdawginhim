#!/usr/bin/env python3
"""
Accumulate levelled lidar slices along a trajectory into a 2D hit map.

Usage:
    python3 scan_map.py <bag_dir> <signals.npz> <lidar_traj.npz> <out_prefix>
        [--band 0.20 0.45] [--res 0.02] [--t0 S --t1 S] [--pitch 1.02]

Uses the poses from lidar_odom.py and the slice of lidar_odom.level_slice
(so both share the mount constants). Writes <out_prefix>_hits.npy (hit
counts, row 0 at min y), <out_prefix>.png (log hit density with the cell
grid of the given pitch, arena frame = first scan) and <out_prefix>.json
(grid origin and resolution). Times are bag receive times; default the whole
trajectory.
"""

import argparse
import json
import math
import os
import sys

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2 as pc2

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import lidar_odom  # noqa: E402


def main() -> int:
    """Build and save the map."""
    ap = argparse.ArgumentParser()
    for a in ('bag', 'signals', 'traj', 'out'):
        ap.add_argument(a)
    ap.add_argument('--band', type=float, nargs=2, default=None)
    ap.add_argument('--res', type=float, default=0.02)
    ap.add_argument('--t0', type=float, default=None)
    ap.add_argument('--t1', type=float, default=None)
    ap.add_argument('--pitch', type=float, default=1.02)
    ap.add_argument('--extent', type=float, nargs=4,
                    default=(-2.5, 3.5, -1.5, 4.0),
                    help='xmin xmax ymin ymax in m')
    a = ap.parse_args()
    if a.band:
        lidar_odom.BAND_M = tuple(a.band)
    sig = np.load(a.signals)
    tr = np.load(a.traj)
    imu = sig['imu']
    t_lo = a.t0 if a.t0 is not None else tr['t'][0]
    t_hi = a.t1 if a.t1 is not None else tr['t'][-1]
    xmin, xmax, ymin, ymax = a.extent
    nx = int(round((xmax - xmin) / a.res))
    ny = int(round((ymax - ymin) / a.res))
    hits = np.zeros((ny, nx), np.int32)

    reader = rosbag2_py.SequentialReader()
    meta = rosbag2_py.Info().read_metadata(a.bag, '')
    reader.open(rosbag2_py.StorageOptions(
        uri=a.bag, storage_id=meta.storage_identifier),
        rosbag2_py.ConverterOptions('cdr', 'cdr'))
    reader.set_filter(rosbag2_py.StorageFilter(topics=['/livox/points']))
    yaw = np.unwrap(tr['yaw'])
    used = 0
    while reader.has_next():
        _, data, tn = reader.read_next()
        t = tn * 1e-9
        if t < t_lo or t > t_hi:
            continue
        msg = deserialize_message(data, PointCloud2)
        xyz = np.array([[p[0], p[1], p[2]] for p in pc2.read_points(
            msg, ('x', 'y', 'z'), skip_nans=True)])
        roll = float(np.interp(t, imu[:, 0], imu[:, 1]))
        pitch = float(np.interp(t, imu[:, 0], imu[:, 2]))
        pts = lidar_odom.level_slice(xyz, roll, pitch)
        px = float(np.interp(t, tr['t'], tr['x']))
        py = float(np.interp(t, tr['t'], tr['y']))
        pyaw = float(np.interp(t, tr['t'], yaw))
        c, s = math.cos(pyaw), math.sin(pyaw)
        wx = px + c * pts[:, 0] - s * pts[:, 1]
        wy = py + s * pts[:, 0] + c * pts[:, 1]
        ix = ((wx - xmin) / a.res).astype(int)
        iy = ((wy - ymin) / a.res).astype(int)
        k = (ix >= 0) & (ix < nx) & (iy >= 0) & (iy < ny)
        np.add.at(hits, (iy[k], ix[k]), 1)
        used += 1
    np.save(a.out + '_hits.npy', hits)
    with open(a.out + '.json', 'w') as f:
        json.dump({'origin_xy': [xmin, ymin], 'resolution_m': a.res,
                   'band_m': list(lidar_odom.BAND_M), 'frames': used,
                   'pitch_m': a.pitch}, f, indent=2)

    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(9, 9))
    ax.imshow(np.log1p(hits), origin='lower', cmap='gray_r',
              extent=(xmin, xmax, ymin, ymax))
    p = a.pitch
    for i in range(int(math.floor(xmin / p)) - 1, int(xmax / p) + 2):
        ax.axvline((i - 0.5) * p, color='C0', lw=0.4, alpha=0.6)
    for j in range(int(math.floor(ymin / p)) - 1, int(ymax / p) + 2):
        ax.axhline((j - 0.5) * p, color='C0', lw=0.4, alpha=0.6)
    sel = (tr['t'] >= t_lo) & (tr['t'] <= t_hi)
    ax.plot(tr['x'][sel], tr['y'][sel], color='C3', lw=0.6)
    ax.set_xlim(xmin, xmax)
    ax.set_ylim(ymin, ymax)
    ax.set_title(f'lidar slice {lidar_odom.BAND_M[0]:.2f}-'
                 f'{lidar_odom.BAND_M[1]:.2f} m, {used} frames; blue lines: '
                 f'cell edges ({p} m), arena frame = first scan')
    ax.set_xlabel('x = i direction (m)')
    ax.set_ylabel('y = j direction (m)')
    fig.tight_layout()
    fig.savefig(a.out + '.png', dpi=110)
    print(f'{used} frames -> {a.out}.png')
    return 0


if __name__ == '__main__':
    sys.exit(main())
