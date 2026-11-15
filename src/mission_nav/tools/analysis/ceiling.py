"""Body pitch/roll from the ceiling plane (lidar) vs IMU orientation."""
import sys, math, numpy as np, rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from fhelp import rot, rp
rng = np.random.default_rng(0)
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=sys.argv[1], storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr','cdr'))
types = {t.name: t.type for t in r.get_all_topics_and_types()}
r.set_filter(rosbag2_py.StorageFilter(topics=['/livox/points','/leg_odom2','/imu/data','/tf_static']))
T=None; imu=None; spd=0; n=0; rows=[]; t0=None
while r.has_next():
    t, raw, rec = r.read_next(); t0=t0 or rec
    m = deserialize_message(raw, get_message(types[t]))
    if t == '/tf_static':
        for tf in m.transforms:
            if tf.child_frame_id == 'livox_frame':
                q=tf.transform.rotation; tr=tf.transform.translation; T=(rot((q.x,q.y,q.z,q.w)), np.array([tr.x,tr.y,tr.z]))
    elif t == '/leg_odom2': spd=math.hypot(m.twist.twist.linear.x, m.twist.twist.linear.y)
    elif t == '/imu/data': q=m.orientation; imu=rp((q.x,q.y,q.z,q.w))
    else:
        n+=1
        if n % 2 or T is None or imu is None: continue
        off={f.name:f.offset for f in m.fields}
        buf=np.frombuffer(bytes(m.data),dtype=np.uint8).reshape(-1,m.point_step)
        p=np.stack([buf[:,off[k]:off[k]+4].copy().view(np.float32)[:,0] for k in 'xyz'],1).astype(float)
        p=p[np.isfinite(p).all(1)&(np.abs(p).sum(1)>0)]
        pb=p@T[0].T+T[1]
        c=pb[(pb[:,2]>0.8)&(np.hypot(pb[:,0],pb[:,1])<6)]
        if len(c) < 300: continue
        best=None
        for _ in range(200):
            s=c[rng.choice(len(c),3,replace=False)]
            nrm=np.cross(s[1]-s[0], s[2]-s[0]); L=np.linalg.norm(nrm)
            if L < 1e-6: continue
            nrm/=L
            if nrm[2] < 0: nrm=-nrm
            if nrm[2] < math.cos(math.radians(40)): continue
            inl=abs((c-s[0])@nrm)<0.03
            if best is None or inl.sum()>best[0]: best=(inl.sum(), inl)
        if best is None or best[0] < 300: continue
        q=c[best[1]]
        A=np.c_[q[:,0], q[:,1], np.ones(len(q))]; (ax_, ay_, cz), *_ = np.linalg.lstsq(A, q[:,2], rcond=None)
        # A level ceiling appears in base_link with z = ax*x + ay*y + c. Nose-down pitch (+) makes it
        # rise ahead: ax = tan(pitch). Roll (+, left side up) makes it rise to the right (-y): ay = -tan(roll).
        rows.append(((rec-t0)*1e-9, spd, math.degrees(math.atan(ax_)), math.degrees(-math.atan(ay_)),
                     math.degrees(imu[1]), math.degrees(imu[0]), cz, best[0]))
a=np.array(rows); np.save(sys.argv[2], a)
print(f'frames with a ceiling plane: {len(a)} of {n//2}; ceiling above base_link median {np.median(a[:,6]):.2f} m')
def cmp(lab, x, y):
    cc=np.corrcoef(x,y)[0,1]; slope, icpt=np.polyfit(x,y,1)
    print(f'  {lab}: corr {cc:+.2f}, fit IMU = {slope:+.2f} * lidar {icpt:+.1f}, median |diff| {np.median(abs(y-x)):.1f} deg, p90 |diff| {np.percentile(abs(y-x),90):.1f} deg')
for lab, sel in (('all', np.ones(len(a),bool)), ('walking', a[:,1]>0.2), ('standing', a[:,1]<=0.05)):
    s=a[sel]
    print(f'{lab} (n={len(s)}): lidar pitch p5..p95 {np.percentile(s[:,2],5):+.1f}..{np.percentile(s[:,2],95):+.1f}, IMU pitch {np.percentile(s[:,4],5):+.1f}..{np.percentile(s[:,4],95):+.1f}; lidar roll {np.percentile(s[:,3],5):+.1f}..{np.percentile(s[:,3],95):+.1f}, IMU roll {np.percentile(s[:,5],5):+.1f}..{np.percentile(s[:,5],95):+.1f}')
    cmp('pitch', s[:,2], s[:,4]); cmp('roll ', s[:,3], s[:,5])
