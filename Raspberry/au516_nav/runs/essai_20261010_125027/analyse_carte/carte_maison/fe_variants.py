"""Compromis coût / précision du front-end (deskew -1). Écrit fe_<nom>.npz et affiche ms/scan."""
import sys, time, math, numpy as np
from common import *
r = load(); t = r['scan_t']
pts = prepare(r, deskew_order=-1)
odo = r['odompose'][:, 1:4]
V = {'ref': dict(), 'rapide': dict(fast_score=0.85, gn_iters=6),
     'rapide_vox4': dict(fast_score=0.85, gn_iters=6, voxel_size=0.04),
     'rapide_vox5': dict(fast_score=0.85, gn_iters=6, voxel_size=0.05)}
for name in sys.argv[1:]:
    fe = cm.FrontEnd(**V[name])
    P = np.zeros((len(t), 3)); SC = np.zeros(len(t))
    for k in range(len(t)):
        P[k], SC[k], _ = fe.step(k, pts[k], odo[k])
    tm = np.array(fe.timing) * 1000
    print('%-12s ms/scan med %.2f moy %.2f p95 %.2f max %.1f | kf %d' % (name, np.median(tm), tm.mean(), np.percentile(tm, 95), tm.max(), len(fe.kf)))
    np.savez('fe_%s.npz' % name, P=P, SC=SC)
