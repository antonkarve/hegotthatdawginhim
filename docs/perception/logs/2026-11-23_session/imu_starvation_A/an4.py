"""IMU sample counts, lidar delivery lag vs FAST-LIO output, leg odometry, 70-97 s."""
import pickle
import sys

import numpy as np

d = pickle.load(open(sys.argv[1], 'rb'))
t0 = d['t0']
li = np.array([r[:2] for r in d['/livox/imu']], dtype=float)
st = (li[:, 1] - t0) / 1e9
print('IMU samples per second 70-93:',
      [(s, int(((st >= s) & (st < s + 1)).sum())) for s in range(70, 93)])
m = (st > 88.5) & (st < 92.0)
print('IMU stamps 88.5-92.0:', m.sum(), ' '.join(f'{x:.3f}' for x in st[m]))
g = np.diff(st)
print('IMU gaps > 0.25 s:', [(round(st[k], 2), round(g[k], 2)) for k in np.where(g > 0.25)[0]])
p = np.array([r[:3] for r in d['/livox/points']], dtype=float)
pr, ps = (p[:, 0] - t0) / 1e9, (p[:, 1] - t0) / 1e9
fo = np.array([r[:5] for r in d['/fastlio/odometry']], dtype=float)
fr, fs = (fo[:, 0] - t0) / 1e9, (fo[:, 1] - t0) / 1e9
print('points stamp, lag, npts | FAST-LIO out minus points recv')
for i in np.where((ps > 89.3) & (ps < 92.6))[0]:
    j = np.argmin(abs(fs - ps[i]))
    f = f'{fr[j] - pr[i]:+.3f}' if abs(fs[j] - ps[i]) < 0.003 else 'none'
    print(f' {ps[i]:.3f} {pr[i] - ps[i]:.3f} {int(p[i, 2])} | {f}')
print('FAST-LIO steps > 0.08 m per scan, 85-93 s:')
for i in np.where((fs > 85) & (fs < 93))[0][1:]:
    dp = np.linalg.norm(fo[i, 2:5] - fo[i - 1, 2:5])
    if dp > 0.08:
        print(f' {fs[i]:.2f} dp={dp:.3f} dz={fo[i, 4] - fo[i - 1, 4]:+.3f}')
L2 = np.array(d['/leg_odom2'], dtype=float)
lr = (L2[:, 0] - t0) / 1e9
print('leg_odom2 84-97 s (t, x, y, |v|):')
for w in np.arange(84, 97, 0.5):
    i = np.argmin(abs(lr - w))
    print(f' {lr[i]:6.2f} {L2[i, 2]:6.3f} {L2[i, 3]:6.3f} {np.linalg.norm(L2[i, 9:11]):.2f}')
