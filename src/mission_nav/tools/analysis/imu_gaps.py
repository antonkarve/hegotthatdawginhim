import sys, numpy as np, rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
bag = sys.argv[1]
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
types = {t.name: t.type for t in r.get_all_topics_and_types()}
want = ['/imu/data', '/leg_odom2', '/livox/imu']
r.set_filter(rosbag2_py.StorageFilter(topics=want))
data = {t: ([], []) for t in want}
while r.has_next():
    t, raw, rec = r.read_next()
    m = deserialize_message(raw, get_message(types[t]))
    data[t][0].append(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)
    data[t][1].append(rec * 1e-9)
for t in want:
    st, rc = map(np.array, data[t])
    ds, dr = np.diff(st), np.diff(rc)
    print(f'{t}: n={len(st)} stamp dt median={np.median(ds)*1e3:.1f} ms p99={np.percentile(ds,99)*1e3:.1f} max={ds.max()*1e3:.1f} ms; '
          f'neg/zero stamp steps={np.sum(ds<=0)}; record dt median={np.median(dr)*1e3:.1f} max={dr.max()*1e3:.1f} ms')
    big = np.where(ds > 0.2)[0]
    for i in big[:10]:
        print(f'   gap {ds[i]:.3f} s at stamp {st[i]-st[0]:.1f} s into topic (record t={rc[i]-rc[0]:.1f} s)')
    # how close stamps track record time (jitter)
    off = rc - st
    print(f'   record-stamp offset spread (p1..p99): {np.percentile(off,1):.4f} .. {np.percentile(off,99):.4f} s (relative {np.percentile(off,99)-np.percentile(off,1):.3f})')
# IMU vs leg odom nearest-stamp distance
imu = np.array(data['/imu/data'][0]); odo = np.array(data['/leg_odom2'][0])
idx = np.clip(np.searchsorted(imu, odo), 1, len(imu)-1)
near = np.minimum(abs(imu[idx]-odo), abs(imu[idx-1]-odo))
print(f'leg_odom->nearest imu: median {np.median(near)*1e3:.1f} ms, max {near.max()*1e3:.1f} ms, >0.2 s: {np.sum(near>0.2)}')
for i in np.where(near > 0.2)[0][:10]:
    print(f'   odom at {odo[i]-odo[0]:.1f} s: nearest imu {near[i]:.3f} s away')
