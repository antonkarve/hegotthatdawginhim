import sqlite3, sys, pickle
import numpy as np
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
db = sqlite3.connect(sys.argv[1])
topics = {r[0]:(r[1],r[2]) for r in db.execute("select id,name,type from topics")}
want = ['/livox/imu','/imu/data','/livox/points','/fastlio/odometry','/leg_odom','/leg_odom2','/joint_states','/camera/color/image_raw/compressed','/tf']
t0 = db.execute("select min(timestamp) from messages").fetchone()[0]
out = {'t0':t0}
for tid,(name,typ) in topics.items():
    if name not in want: continue
    cls = get_message(typ)
    rows=[]
    for ts,data in db.execute("select timestamp,data from messages where topic_id=? order by timestamp",(tid,)):
        if name=='/camera/color/image_raw/compressed':
            # header only: cheap partial deserialize not available; deserialize anyway
            m=deserialize_message(data,cls); rows.append((ts, m.header.stamp.sec*1e9+m.header.stamp.nanosec)); continue
        m=deserialize_message(data,cls)
        if name=='/tf':
            for tr in m.transforms:
                s=tr.header.stamp; q=tr.transform.rotation; p=tr.transform.translation
                rows.append((ts,s.sec*1e9+s.nanosec,tr.header.frame_id+'>'+tr.child_frame_id,p.x,p.y,p.z,q.x,q.y,q.z,q.w))
            continue
        st=m.header.stamp.sec*1e9+m.header.stamp.nanosec
        if typ.endswith('Imu'):
            rows.append((ts,st,m.angular_velocity.x,m.angular_velocity.y,m.angular_velocity.z,m.linear_acceleration.x,m.linear_acceleration.y,m.linear_acceleration.z))
        elif typ.endswith('PointCloud2'):
            # point count and per-point time span
            n=m.width*m.height
            rows.append((ts,st,n))
        elif typ.endswith('Odometry'):
            p=m.pose.pose.position; q=m.pose.pose.orientation; v=m.twist.twist
            rows.append((ts,st,p.x,p.y,p.z,q.x,q.y,q.z,q.w,v.linear.x,v.linear.y,v.linear.z,v.angular.x,v.angular.y,v.angular.z))
        elif typ.endswith('PoseWithCovarianceStamped'):
            p=m.pose.pose.position; q=m.pose.pose.orientation
            rows.append((ts,st,p.x,p.y,p.z,q.x,q.y,q.z,q.w))
        elif typ.endswith('JointState'):
            rows.append((ts,st))
    out[name]=rows
    print(name,len(rows),flush=True)
pickle.dump(out,open(sys.argv[2],'wb'))
