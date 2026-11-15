import sys, math, numpy as np, rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from fhelp import rot
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=sys.argv[1], storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr','cdr'))
types = {t.name: t.type for t in r.get_all_topics_and_types()}
r.set_filter(rosbag2_py.StorageFilter(topics=['/livox/points','/leg_odom2','/tf_static']))
T=None; spd=1; z=None; n=0; picks=[]; t0=None
want=[float(v) for v in sys.argv[3].split(',')]
while r.has_next():
    t, raw, rec = r.read_next(); t0=t0 or rec; ts=(rec-t0)*1e-9
    m = deserialize_message(raw, get_message(types[t]))
    if t == '/tf_static':
        for tf in m.transforms:
            if tf.child_frame_id == 'livox_frame':
                q=tf.transform.rotation; tr=tf.transform.translation; T=(rot((q.x,q.y,q.z,q.w)), np.array([tr.x,tr.y,tr.z]))
    elif t == '/leg_odom2': spd=math.hypot(m.twist.twist.linear.x,m.twist.twist.linear.y); z=m.pose.pose.position.z
    elif T is not None and want and ts >= want[0]:
        want.pop(0)
        off={f.name:f.offset for f in m.fields}
        buf=np.frombuffer(bytes(m.data),dtype=np.uint8).reshape(-1,m.point_step)
        p=np.stack([buf[:,off[k]:off[k]+4].copy().view(np.float32)[:,0] for k in 'xyz'],1).astype(float)
        p=p[np.isfinite(p).all(1)&(np.abs(p).sum(1)>0)]
        picks.append((ts, spd, z, p, p@T[0].T+T[1]))
fig, axs = plt.subplots(len(picks), 2, figsize=(11, 3.2*len(picks)))
for row, (ts, spd, z, pl, pb) in zip(axs, picks):
    for ax, pts, frame in ((row[0], pl, 'livox_frame (raw)'), (row[1], pb, 'base_link (static TF applied)')):
        s=(abs(pts[:,1])<0.4)&(pts[:,0]>-1)&(pts[:,0]<5)
        ax.scatter(pts[s,0], pts[s,2], s=0.3, c='k')
        ax.axhline(0, color='grey', lw=0.5)
        if frame.startswith('base'): ax.axhline(-z, color='r', lw=0.8, ls='--', label=f'-leg z ({-z:.2f})'); ax.legend(loc='upper right', fontsize=7)
        ax.set_xlim(-1,5); ax.set_ylim(-1.0,2.0); ax.set_aspect('equal'); ax.set_title(f't={ts:.0f}s speed={spd:.2f}: {frame}, |y|<0.4 m', fontsize=8)
fig.tight_layout(); fig.savefig(sys.argv[2], dpi=90)
