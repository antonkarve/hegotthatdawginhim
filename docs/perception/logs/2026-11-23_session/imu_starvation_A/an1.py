import pickle, numpy as np
d=pickle.load(open(__import__('sys').argv[1],'rb')); t0=d['t0']
for name in ['/livox/imu','/imu/data','/livox/points','/fastlio/odometry','/leg_odom','/leg_odom2','/joint_states','/camera/color/image_raw/compressed']:
    a=np.array([r[:2] for r in d[name]],dtype=float)
    rt=(a[:,0]-t0)/1e9; st=(a[:,1]-t0)/1e9
    lat=rt-st
    print(f"\n{name} n={len(a)} median latency(recv-stamp)={np.median(lat):.3f}s  stamp-monotonic-violations={np.sum(np.diff(st)<0)}")
    # per 10 s: recv rate, stamp rate, lat p50/max, max recv gap, max stamp gap
    for w in range(60,130,5):
        m=(rt>=w)&(rt<w+5)
        if m.sum()<2: print(f" {w:4d} n={m.sum()}"); continue
        ms=(st>=w)&(st<w+5)
        print(f" {w:4d} recvHz={m.sum()/5:6.1f} stampHz={ms.sum()/5:6.1f} lat50={np.median(lat[m]):.3f} latmax={lat[m].max():.3f} maxRecvGap={np.diff(rt[m]).max():.3f} maxStampGap={np.diff(np.sort(st[ms])).max() if ms.sum()>1 else -1:.3f}")
