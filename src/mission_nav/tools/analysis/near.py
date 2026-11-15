import sys, numpy as np, rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan
for name in sys.argv[1:]:
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=name, storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr','cdr'))
    r.set_filter(rosbag2_py.StorageFilter(topics=['/mission_nav/scan']))
    hist=np.zeros(8); rng=[]; n=0
    while r.has_next():
        _, raw, _ = r.read_next(); s=deserialize_message(raw, LaserScan); n+=1
        rg=np.array(s.ranges); a=s.angle_min+np.arange(len(rg))*s.angle_increment
        f=np.isfinite(rg)&(rg<1.5)
        sec=((np.degrees(a[f])+22.5)%360//45).astype(int); np.add.at(hist,sec,1); rng.append(rg[f])
    rng=np.concatenate(rng)
    labels=['front','front-left','left','back-left','back','back-right','right','front-right']
    print(name.split('/')[-1]+': near (<1.5 m) returns per frame by sector: '+', '.join(f'{l} {h/n:.1f}' for l,h in zip(labels,hist)))
    print('   range histogram (m): '+' '.join(f'{e:.2f}:{c}' for c,e in zip(*np.histogram(rng,bins=[0.45,0.6,0.75,0.9,1.05,1.2,1.35,1.5]))))
