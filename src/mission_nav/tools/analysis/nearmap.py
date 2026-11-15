import sys, numpy as np, rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
fig, axs = plt.subplots(1, 2, figsize=(10, 5))
for ax, name in zip(axs, sys.argv[2:]):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=name, storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr','cdr'))
    r.set_filter(rosbag2_py.StorageFilter(topics=['/mission_nav/scan']))
    xs=[]; ys=[]
    while r.has_next():
        _, raw, _ = r.read_next(); s=deserialize_message(raw, LaserScan)
        rg=np.array(s.ranges); a=s.angle_min+np.arange(len(rg))*s.angle_increment
        f=np.isfinite(rg)&(rg<2.5); xs.append(rg[f]*np.cos(a[f])); ys.append(rg[f]*np.sin(a[f]))
    x=np.concatenate(xs); y=np.concatenate(ys)
    h=ax.hist2d(y, x, bins=100, range=[[-2.5,2.5],[-2.5,2.5]], cmap='magma', norm=matplotlib.colors.LogNorm())
    ax.set_aspect('equal'); ax.invert_xaxis(); ax.set_xlabel('y left (m)'); ax.set_ylabel('x forward (m)')
    ax.set_title(name.rstrip('/').split('/')[-1] + ': scan returns < 2.5 m, robot frame')
    for rr in (0.45, 1.1): ax.add_patch(plt.Circle((0,0), rr, fill=False, color='cyan', lw=0.8, ls='--'))
fig.tight_layout(); fig.savefig(sys.argv[1], dpi=100)
