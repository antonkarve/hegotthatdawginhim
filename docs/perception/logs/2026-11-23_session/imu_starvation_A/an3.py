import pickle, numpy as np
d=pickle.load(open(__import__('sys').argv[1],'rb')); t0=d['t0']
li=np.array(d['/livox/imu'],dtype=float); st=(li[:,1]-t0)/1e9
g=li[:,2:5]; a=li[:,5:8]; gm=np.linalg.norm(g,axis=1); am=np.linalg.norm(a,axis=1)
print("acc norm median (units?)", np.median(am))
print("per 1s window: gyro |w| p95, max (rad/s); acc |a| std, max")
for w in np.arange(80,96,1.0):
    m=(st>=w)&(st<w+1)
    if m.sum()<2: print(w,'n',m.sum()); continue
    print(f"{w:5.0f} n={m.sum():3d} w95={np.percentile(gm[m],95):.2f} wmax={gm[m].max():.2f} astd={am[m].std():.3f} amax={am[m].max():.2f} amin={am[m].min():.2f}")
print("\nwhole bag 0-92: gyro max, 99th pct; acc std per s max")
m=st<92; print(gm[m].max(), np.percentile(gm[m],99))
for lo,hi in [(0,20),(20,30),(30,60),(60,75),(75,85),(85,92)]:
    m=(st>=lo)&(st<hi); print(f" {lo}-{hi}s: wmax={gm[m].max():.2f} w99={np.percentile(gm[m],99):.2f} amax={am[m].max():.2f} astd={am[m].std():.3f}")
print("\nsamples around gap edges")
for e in [90.125,90.819,91.044,91.690]:
    i=np.argmin(abs(st-e))
    for j in range(i-3,i+4):
        print(f"  {st[j]:8.3f} gyro=({g[j,0]:+.2f},{g[j,1]:+.2f},{g[j,2]:+.2f}) acc=({a[j,0]:+.2f},{a[j,1]:+.2f},{a[j,2]:+.2f})")
    print()
