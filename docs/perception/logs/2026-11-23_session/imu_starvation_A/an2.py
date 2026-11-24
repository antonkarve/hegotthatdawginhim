import pickle, numpy as np
d=pickle.load(open(__import__('sys').argv[1],'rb')); t0=d['t0']
def arr(n): return np.array([r[:2]+tuple(r[2:]) for r in d[n]],dtype=float)
li=arr('/livox/imu'); rt=(li[:,0]-t0)/1e9; st=(li[:,1]-t0)/1e9
pts=arr('/livox/points'); prt=(pts[:,0]-t0)/1e9; pst=(pts[:,1]-t0)/1e9
fo=arr('/fastlio/odometry'); frt=(fo[:,0]-t0)/1e9; fst=(fo[:,1]-t0)/1e9
cam=arr('/camera/color/image_raw/compressed'); cst=(cam[:,1]-t0)/1e9
lo=arr('/leg_odom'); lrt=(lo[:,0]-t0)/1e9
W0,W1=84,97
print("== gaps > 0.1 s in stamps, %d-%d s"%(W0,W1))
for nm,s in [('livox_imu',st),('livox_points',pst),('fastlio',fst),('front_cam',cst),('leg_odom_recv',lrt)]:
    m=(s>W0)&(s<W1); ss=np.sort(s[m]); g=np.diff(ss)
    thr=0.1 if nm!='livox_points' and nm!='fastlio' else 0.15
    print(nm, [(round(ss[i],3),round(g[i],3)) for i in np.where(g>thr)[0]])
# fastlio stamps vs points stamps
ps=set(np.round(pst,3)); 
miss=[x for x in fst if round(x,3) not in ps and not any(abs(x-p)<0.002 for p in pst[(pst>x-1)&(pst<x+1)])]
print("fastlio stamps not in /livox/points (whole bag):",len(miss), "of", len(fst), [round(x,2) for x in miss[:30]])
missp=[x for x in pst if not np.any(np.abs(fst-x)<0.002)]
print("points stamps with no fastlio output:",len(missp), [round(x,2) for x in missp if 80<x<100])
print("\n fastlio odom, 88-96 s: stamp recv x y z |v| |w|")
for i in np.where((fst>88)&(fst<96))[0]:
    r=fo[i]; print(f"{fst[i]:8.3f} {frt[i]:8.3f} {r[2]:7.3f} {r[3]:7.3f} {r[4]:7.3f}  v={np.linalg.norm(r[9:12]):.2f} w={np.linalg.norm(r[12:15]):.2f}")
