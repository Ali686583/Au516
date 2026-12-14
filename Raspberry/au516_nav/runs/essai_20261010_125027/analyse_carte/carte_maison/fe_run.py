"""Front-end seul (odométrie lidar), options de redressement. Usage: fe_run.py sortie.npz ordre [source_w]"""
import sys, time, math, numpy as np
from common import *
r = load(); t = r['scan_t']
order = int(sys.argv[2]); src = sys.argv[3] if len(sys.argv) > 3 else 'odom'
w_over = None
if src == 'lidar':  # vitesse angulaire estimée par le front-end sans redressement (lissée)
    P0 = np.load('fe_nodeskew.npz')['P']; y = np.unwrap(P0[:, 2])
    w_over = np.gradient(y, t)
    w_over = np.convolve(w_over, np.ones(3) / 3, mode='same')
elif src == 'odomx':
    _, w = odom_at(r, t - 0.05); w_over = 1.135 * w
pts = prepare(r, deskew_order=order, w_override=w_over)
fe = cm.FrontEnd()
odo = r['odompose'][:, 1:4]
P = np.zeros((len(t), 3)); SC = np.full(len(t), np.nan); KF = np.zeros(len(t), bool)
for k in range(len(t)):
    P[k], SC[k], KF[k] = fe.step(k, pts[k], odo[k])
print(sys.argv[1], 'kf', len(fe.kf), 'ms/scan med %.2f p95 %.2f' % (1000 * np.median(fe.timing), 1000 * np.percentile(fe.timing, 95)), 'score med %.3f' % np.nanmedian(SC))
np.savez(sys.argv[1], P=P, SC=SC, KF=KF)
