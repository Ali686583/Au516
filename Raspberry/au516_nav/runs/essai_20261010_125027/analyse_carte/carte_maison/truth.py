"""Vérité terrain par repassages : pour des scans de référence du tour 1, retrouve le même lieu à
chaque tour (profil invariant en rotation) puis recale finement scan contre scan.
Sortie truth.npz : k0, k, lap, rel (pose de k dans le repère de k0, cap NON déroulé), score."""
import numpy as np, math, time
from common import *
from place_rec import profiles, best_shift

r = load(); t = r['scan_t'] - r['t_act']
P = np.load('profiles.npy') if os.path.exists('profiles.npy') else profiles(r)
pts = prepare(r, deskew_order=0)
LAP = 30.7
refs = [k for k in range(len(t)) if 1.0 <= t[k] <= 1.0 + LAP][::4]
rows = []
t0 = time.time()
for k0 in refs:
    d, s = best_shift(P, P[k0])
    F = cm.make_field(cm.voxel(pts[k0], 0.02), res=0.02, sigma=0.03)
    for n in range(1, 9):
        tc = t[k0] + n * LAP
        win = np.where(np.abs(t - tc) < 7.0)[0]
        if win.size == 0: continue
        k = win[np.argmin(d[win])]
        if not np.isfinite(d[k]) or d[k] > 0.15: continue
        init = np.array([0.0, 0.0, -math.radians(2.0 * s[k])])
        q = cm.voxel(pts[k], 0.03)
        pose, sc, amb, _ = cm.match_wide(F, q, init, lin=0.35, ang=math.radians(8), sep_lin=0.12, sep_ang=math.radians(5))
        # vérif. symétrique (k0 contre k)
        F2 = cm.make_field(cm.voxel(pts[k], 0.02), res=0.02, sigma=0.03)
        inv0 = cm.inverse(pose)
        pose2, sc2 = cm.match(F2, cm.voxel(pts[k0], 0.03), inv0, lin=0.06, ang=math.radians(2), dang=math.radians(0.5))
        sym = cm.compose(pose, pose2)  # ~0 si cohérent
        rows.append([k0, k, n, pose[0], pose[1], pose[2], sc, amb, d[k], sc2, math.hypot(sym[0], sym[1]), abs(sym[2])])
print('time %.1f s, %d paires' % (time.time() - t0, len(rows)))
A = np.array(rows)
np.save('truth_raw.npy', A)
good = (A[:, 6] > 0.6) & (A[:, 9] > 0.6) & (A[:, 10] < 0.05) & (A[:, 11] < math.radians(2))
print('bonnes', good.sum(), '/', len(A))
print('score med', np.median(A[:, 6]), 'amb med', np.median(A[:, 7]))
np.save('truth.npy', A[good])
