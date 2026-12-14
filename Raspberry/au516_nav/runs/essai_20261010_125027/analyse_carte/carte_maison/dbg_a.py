import math, numpy as np
from common import *
from eval_truth import evaluate
r = load(); t = r['scan_t'] - r['t_act']
pts = prepare(r, deskew_order=-1); odo = r['odompose'][:, 1:4]
A = np.load('truth.npy'); k0 = A[:, 0].astype(int); k1 = A[:, 1].astype(int)
m = (t[k1] < 34.0)
print('paires dans [0,34] s :', m.sum(), 't refs', np.round(t[k0[m]], 1), 't revisite', np.round(t[k1[m]], 1))
S = cm.Slam(lc_every=10**9, verbose=False)
k_end = int(np.searchsorted(t, 34.0))
Pfe = np.zeros((len(t), 3)); kf_of = np.full(len(t), -1)
for k in range(k_end):
    S.step(k, t[k], pts[k], odo[k]); Pfe[k] = S.fe.pose; kf_of[k] = len(S.fe.kf) - 1
T = np.array(S.times)
for k in [i for i in range(len(S.nodes)) if T[i] > T[-1] - 4.0]:
    S._try_loops(k)
for (j, k, sc, sth) in S.loops:
    e = [x for x in S.edges if x[0] == j and x[1] == k][0]
    zfe = cm.between(S.fe.kf[j]['pose'], S.fe.kf[k]['pose'])
    print('boucle %d(t %.1f)->%d(t %.1f) z_lc th %.2f deg | FE th %.2f deg | diff %.2f deg, dpos %.3f m' % (j, T[j], k, T[k], math.degrees(e[2][2]), math.degrees(zfe[2]), math.degrees(cm.wrap(e[2][2] - zfe[2])), math.hypot(*(e[2][:2] - zfe[:2]))))
S.optimize(iters=20)
P1 = S.scan_poses(kf_of[:k_end], Pfe[:k_end])
Pfull = np.zeros((len(t), 3)); Pfull[:k_end] = P1
Pf2 = np.zeros((len(t), 3)); Pf2[:k_end] = Pfe[:k_end]
for name, P in [('FE', Pf2), ('tour1 corrigé', Pfull), ('SLAM complet', np.load('slam_cov.npz')['P'])]:
    _, eh, ep = evaluate(P, A[m], t)
    print('%-14s vérité tour+1 : cap err med %.2f deg (moy %.2f), pos med %.1f cm' % (name, np.median(eh), eh.mean(), 100 * np.median(ep)))
