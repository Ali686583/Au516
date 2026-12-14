"""Rejoue l'essai avec le SLAM maison complet. Usage: slam_run.py sortie.npz [deskew_order] [kmax]"""
import sys, time, math, numpy as np
from common import *
r = load(); t = r['scan_t']
order = int(sys.argv[2]) if len(sys.argv) > 2 else -1
kmax = int(sys.argv[3]) if len(sys.argv) > 3 else len(t)
pts = prepare(r, deskew_order=order)
OPT_EVERY = int(sys.argv[4]) if len(sys.argv) > 4 else 1
S = cm.Slam(verbose=False, optimize_every=OPT_EVERY)
odo = r['odompose'][:, 1:4]
Pfe = np.zeros((len(t), 3)); SC = np.full(len(t), np.nan); kf_of = np.full(len(t), -1)
t0 = time.time(); tt = []
for k in range(kmax):
    a = time.perf_counter()
    _, SC[k], nk = S.step(k, t[k], pts[k], odo[k])
    tt.append(time.perf_counter() - a)
    Pfe[k] = S.fe.pose
    kf_of[k] = len(S.fe.kf) - 1
S.optimize(iters=20)
P = S.scan_poses(kf_of[:kmax], Pfe[:kmax])
tt = np.array(tt) * 1000
print('total %.1f s ; par scan med %.2f ms p95 %.2f max %.1f ; kf %d ; boucles %d ; t_lc med %.1f ms ; t_opt med %.1f ms max %.1f (n=%d)' % (
    time.time() - t0, np.median(tt), np.percentile(tt, 95), tt.max(), len(S.nodes), len(S.loops),
    1000 * np.median(S.t_lc) if S.t_lc else 0, 1000 * np.median(S.t_opt), 1000 * np.max(S.t_opt), len(S.t_opt)))
w = S.weights; nl = len(S.loops)
print('poids des boucles: <0.5 : %d / %d' % (np.sum(w[-nl:] < 0.5) if nl else 0, nl))
np.savez(sys.argv[1], P=P, Pfe=Pfe[:kmax], SC=SC[:kmax], kf_of=kf_of[:kmax], nodes=np.array(S.nodes),
         kf_i=np.array([k['i'] for k in S.fe.kf]), loops=np.array(S.loops), tt=tt)
