import sys, numpy as np, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
from common import *
r = load(); t = r['scan_t']
d = np.load(sys.argv[1]); P = d['P']
pts = prepare(r, deskew_order=int(sys.argv[3]) if len(sys.argv) > 3 else 0)
ta = t - r['t_act']
fig, ax = plt.subplots(2, 4, figsize=(24, 12))
segs = [(-20, 40), (40, 80), (80, 120), (120, 160), (160, 200), (200, 245)]
for a, (lo, hi) in zip(ax.ravel(), segs):
    ks = np.where((ta >= lo) & (ta < hi))[0][::2]
    W = np.vstack([cm.transform(P[k], pts[k]) for k in ks])
    a.plot(W[:, 0], W[:, 1], 'k.', ms=0.5); a.plot(P[ks, 0], P[ks, 1], 'r-', lw=0.8)
    a.set_aspect('equal'); a.set_title('%s  t %d..%d s' % (sys.argv[1], lo, hi)); a.grid()
a = ax.ravel()[6]
a.plot(ta, np.degrees(np.unwrap(P[:, 2])), label='lidar FE'); a.plot(ta, np.degrees(np.unwrap(r['odompose'][:, 3])), label='odom'); a.plot(ta, np.degrees(np.unwrap(r['slam'][:, 3])), label='slam'); a.legend(); a.grid()
a = ax.ravel()[7]
a.plot(ta, d['SC']); a.set_title('score')
plt.tight_layout(); plt.savefig(sys.argv[2], dpi=60)
