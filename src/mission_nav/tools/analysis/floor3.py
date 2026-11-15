import sys, math, numpy as np, rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from fhelp import rot, rp, rpy_mat
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=sys.argv[1], storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr','cdr'))
types = {t.name: t.type for t in r.get_all_topics_and_types()}
r.set_filter(rosbag2_py.StorageFilter(topics=['/livox/points','/leg_odom2','/imu/data','/tf_static']))
T=None; z=None; tilt=None; spd=0; n=0; t0=None; acc={}
while r.has_next():
    t, raw, rec = r.read_next(); t0=t0 or rec; ts=(rec-t0)*1e-9
    m = deserialize_message(raw, get_message(types[t]))
    if t == '/tf_static':
        for tf in m.transforms:
            if tf.child_frame_id == 'livox_frame':
                q=tf.transform.rotation; tr=tf.transform.translation; T=(rot((q.x,q.y,q.z,q.w)), np.array([tr.x,tr.y,tr.z]))
    elif t == '/leg_odom2': z=m.pose.pose.position.z; spd=math.hypot(m.twist.twist.linear.x,m.twist.twist.linear.y)
    elif t == '/imu/data': q=m.orientation; tilt=rp((q.x,q.y,q.z,q.w))
    else:
        n+=1
        if n % 2 or T is None or z is None or tilt is None: continue
        off={f.name:f.offset for f in m.fields}
        buf=np.frombuffer(bytes(m.data),dtype=np.uint8).reshape(-1,m.point_step)
        p=np.stack([buf[:,off[k]:off[k]+4].copy().view(np.float32)[:,0] for k in 'xyz'],1).astype(float)
        p=p[np.isfinite(p).all(1)&(np.abs(p).sum(1)>0)]
        pf=(p@T[0].T+T[1])@rpy_mat(*tilt).T          # level frame centred on base_link (no z offset)
        d=np.hypot(pf[:,0],pf[:,1]); sel=(d>0.5)&(d<6)&(pf[:,2]<0.3)&(pf[:,2]>-0.8)
        key = 'A: first 10 s' if ts < 10 else ('B: walking' if spd > 0.2 else 'C: still, after 10 s')
        acc.setdefault(key, [[], []]); acc[key][0].append(pf[sel,2]); acc[key][1].append(z)
for key in sorted(acc):
    zz=np.concatenate(acc[key][0]); zl=np.array(acc[key][1])
    h,e=np.histogram(zz, bins=np.arange(-0.8,0.301,0.02))
    top=np.argsort(h)[::-1][:3]
    print(f'{key}: frames {len(zl)}, leg z median {np.median(zl):.3f} m, points {len(zz)}')
    print('   strongest 2 cm bins (height below base_link origin, level frame): ' + ', '.join(f'{e[i]+0.01:+.2f} m ({h[i]*100/len(zz):.1f}%)' for i in top))
    print('   ' + ' '.join(f'{e[i]+0.01:+.2f}:{h[i]*100/len(zz):.0f}' for i in range(len(h)) if h[i]*100/len(zz) >= 2))
