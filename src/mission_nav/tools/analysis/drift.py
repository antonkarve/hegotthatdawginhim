import sys, math, numpy as np, rosbag2_py
from rclpy.serialization import deserialize_message
from tf2_msgs.msg import TFMessage
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import LaserScan
from PIL import Image
out = sys.argv[1]
def yaw(q): return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
res = {}
for name in sys.argv[2:]:
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=name, storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr','cdr'))
    mo=[]; od=[]; near=[]; total=[]; last_map=None; t0=None
    while r.has_next():
        topic, raw, rec = r.read_next(); t0 = t0 or rec; t=(rec-t0)*1e-9
        if topic == '/tf':
            for tf in deserialize_message(raw, TFMessage).transforms:
                if tf.header.frame_id=='map' and tf.child_frame_id=='odom':
                    tr=tf.transform.translation; mo.append((t, tr.x, tr.y, yaw(tf.transform.rotation)))
        elif topic == '/mission_nav/odom':
            m=deserialize_message(raw, Odometry); p=m.pose.pose.position; od.append((t,p.x,p.y,yaw(m.pose.pose.orientation)))
        elif topic == '/mission_nav/scan':
            s=deserialize_message(raw, LaserScan); rg=np.array(s.ranges); f=np.isfinite(rg)
            near.append(np.sum(f&(rg<1.5))); total.append(np.sum(f))
        elif topic == '/map':
            last_map=deserialize_message(raw, OccupancyGrid)
    mo=np.array(mo); od=np.array(od)
    # SLAM correction: map->odom. Its change over the run is leg-odometry drift as seen by SLAM.
    dxy=np.hypot(mo[:,1]-mo[0,1], mo[:,2]-mo[0,2]); dyaw=np.degrees(np.angle(np.exp(1j*(mo[:,3]-mo[0,3]))))
    steps=np.hypot(np.diff(mo[:,1]),np.diff(mo[:,2])); ysteps=np.degrees(abs(np.angle(np.exp(1j*np.diff(mo[:,3])))))
    path=np.sum(np.hypot(np.diff(od[:,1]),np.diff(od[:,2]))); turn=np.degrees(np.sum(abs(np.angle(np.exp(1j*np.diff(od[:,3]))))))
    lab=name.rstrip('/').split('/')[-1]
    print(f'{lab}: leg odom path {path:.1f} m, turned {turn:.0f} deg')
    print(f'   SLAM correction (map->odom) at end: {dxy[-1]*100:.0f} cm, {dyaw[-1]:+.1f} deg; max over run {dxy.max()*100:.0f} cm, {abs(dyaw).max():.1f} deg')
    print(f'   => leg-odometry drift about {dxy[-1]/path*100:.1f} % of distance, {abs(dyaw[-1])/turn*100:.2f} % of turning')
    print(f'   largest single correction step: {steps.max()*100:.1f} cm, {ysteps.max():.1f} deg (at {mo[1+steps.argmax(),0]:.0f} s / {mo[1+ysteps.argmax(),0]:.0f} s); steps >5 cm: {np.sum(steps>0.05)}')
    print(f'   scan returns <1.5 m per frame: mean {np.mean(near):.1f} of {np.mean(total):.0f} finite; p95 {np.percentile(near,95):.0f}')
    g=last_map; w,h=g.info.width,g.info.height; d=np.array(g.data,dtype=np.int16).reshape(h,w)[::-1]
    img=np.where(d<0,205,254-d*254//100).astype(np.uint8)
    occ=np.sum(d>=65); free=np.sum((d>=0)&(d<20))
    print(f'   final map {w}x{h}, occupied cells {occ}, free cells {free}')
    Image.fromarray(img).resize((w*2,h*2),Image.NEAREST).save(f'{out}/{lab}_map.png')
    res[lab]=(mo,dxy,dyaw)
# plot correction over time
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
fig,ax=plt.subplots(2,1,figsize=(7,5),sharex=True)
for lab,(mo,dxy,dyaw) in res.items():
    ax[0].plot(mo[:,0],dxy*100,label=lab); ax[1].plot(mo[:,0],dyaw,label=lab)
ax[0].set_ylabel('map->odom shift (cm)'); ax[1].set_ylabel('map->odom yaw (deg)'); ax[1].set_xlabel('replay time (s)')
ax[0].legend(); ax[0].set_title('SLAM correction to leg odometry, lab_walk'); fig.tight_layout(); fig.savefig(f'{out}/slam_correction.png',dpi=110)
