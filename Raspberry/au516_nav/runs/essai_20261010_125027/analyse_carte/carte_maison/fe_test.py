import time, math, numpy as np
from common import *
r = load()
t = r['scan_t']; i0 = np.searchsorted(t, r['t_act'] - 1.0)
pts = prepare(r, deskew_order=0)
fe = cm.FrontEnd()
odo = r['odompose'][:, 1:4]
P = np.zeros((len(t), 3)); SC = np.full(len(t), np.nan)
t0 = time.time()
for k in range(len(t)):
    P[k], SC[k], _ = fe.step(k, pts[k], odo[k])
print('time', time.time() - t0, 'kf', len(fe.kf), 'ms/scan median', 1000*np.median(fe.timing), 'p95', 1000*np.percentile(fe.timing, 95))
yaw = np.unwrap(P[:, 2]); yo = np.unwrap(odo[:, 2]); ys = np.unwrap(r['slam'][:, 3])
print('turns lidarFE', (yaw[-1]-yaw[0])/2/np.pi, 'odom', (yo[-1]-yo[0])/2/np.pi, 'slam', (ys[-1]-ys[0])/2/np.pi)
print('score median', np.nanmedian(SC), 'p5', np.nanpercentile(SC, 5))
np.savez('fe_nodeskew.npz', P=P, SC=SC)
