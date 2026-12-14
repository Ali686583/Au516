import math, numpy as np
from common import *
r = load(); t = r['scan_t'] - r['t_act']
pts = prepare(r, deskew_order=-1); odo = r['odompose'][:, 1:4]
S = cm.Slam(lc_every=10**9, verbose=True)
k_end = int(np.searchsorted(t, 34.0))
for k in range(k_end):
    S.step(k, t[k], pts[k], odo[k])
T = np.array(S.times); N = np.array(S.nodes)
print('kf times', np.round(T[:15], 1), '...', np.round(T[-10:], 1))
for k in [i for i in range(len(N)) if T[i] > T[-1] - 4.0]:
    old = np.where(T < T[k] - 15)[0]
    d = np.hypot(N[old, 0] - N[k, 0], N[old, 1] - N[k, 1])
    print('kf %d t %.1f  plus proche ancien %d (t %.1f) d=%.2f' % (k, T[k], old[np.argmin(d)], T[old[np.argmin(d)]], d.min()))
    S._try_loops(k)
print('--- détail covariance')
for k in [71, 73, 75]:
    j = 1
    kf = S.fe.kf
    W = np.vstack([cm.transform(N[m], kf[m]['pts']) for m in range(0, 13)])
    F = cm.make_field(W, coarse=True)
    pose, sc, C, _ = cm.match_loop(F, kf[k]['pts'], N[k])
    sd = np.sqrt(np.diag(C)); ev, V = np.linalg.eigh(C[:2, :2])
    print('kf', k, 'score %.2f' % sc, 'sd x %.3f y %.3f th %.2f deg' % (sd[0], sd[1], np.degrees(sd[2])), 'axes %.3f %.3f' % tuple(np.sqrt(ev)), 'dir grand axe %.0f deg' % np.degrees(np.arctan2(V[1, 1], V[0, 1])), 'cap noeud %.0f' % np.degrees(N[k][2]))
