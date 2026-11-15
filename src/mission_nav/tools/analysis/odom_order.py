import sys, numpy as np, rosbag2_py
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry
for name in sys.argv[1:]:
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=name, storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr','cdr'))
    r.set_filter(rosbag2_py.StorageFilter(topics=['/mission_nav/odom']))
    st=[]; rc=[]
    while r.has_next():
        _, raw, rec = r.read_next(); m=deserialize_message(raw, Odometry)
        st.append(m.header.stamp.sec+m.header.stamp.nanosec*1e-9); rc.append(rec*1e-9)
    st=np.array(st); d=np.diff(st); rc=np.array(rc)
    bad=np.where(d<=0)[0]
    print(f'{name.split("/")[-1]}: n={len(st)} non-increasing steps={len(bad)}, worst {d.min()*1e3:.1f} ms')
    for i in bad[:8]: print(f'   at {rc[i]-rc[0]:.1f} s: step {d[i]*1e3:.1f} ms')
