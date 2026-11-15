import sys, math, numpy as np, rosbag2_py
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=sys.argv[1], storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr','cdr'))
r.set_filter(rosbag2_py.StorageFilter(topics=['/leg_odom2']))
t0=None; rows=[]
while r.has_next():
    _, raw, rec = r.read_next(); m=deserialize_message(raw, Odometry)
    t0 = t0 or rec
    p=m.pose.pose.position; q=m.pose.pose.orientation
    rows.append(((rec-t0)*1e-9, p.x, p.y, math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))))
a=np.array(rows)
for s in range(0, int(a[-1,0]), 10):
    w=(a[:,0]>=s)&(a[:,0]<s+10); b=a[w]
    dist=np.sum(np.hypot(np.diff(b[:,1]),np.diff(b[:,2]))); turn=np.sum(abs(np.angle(np.exp(1j*np.diff(b[:,3])))))
    print(f'{s:3d}-{s+10:3d} s: moved {dist:4.1f} m, turned {math.degrees(turn):5.0f} deg')
print('start', a[0,1:3], 'end', a[-1,1:3], 'net', np.hypot(*(a[-1,1:3]-a[0,1:3])))
