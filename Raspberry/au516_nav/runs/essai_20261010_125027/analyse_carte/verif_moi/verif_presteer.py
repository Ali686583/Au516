"""Vérification indépendante : rotation réelle (ICP scan contre scan) pendant les PRESTEER,
comparée à l'odométrie enregistrée et à l'odométrie rejouée avec braquage retardé.
Code écrit sans reprendre celui des agents."""
import json, math, sys
import numpy as np
from scipy.spatial import cKDTree

RUN = sys.argv[1]
d = np.load(RUN + '/fusion.npz')
odom, wheel, cmd = d['odom'], d['wheel'], d['cmd']
scans, st = d['scans'], d['scan_t']
amin, inc = float(d['amin']), float(d['inc'])
L = 0.172
CAL_RAD = (-0.2548, 0.3246)

dbg = [json.loads(l) for l in open(RUN + '/nav_debug.jsonl', encoding='utf-8') if l.strip()]
tdb = np.array([r['t'] for r in dbg]); etat = np.array([r['etat'] for r in dbg])

ang = amin + inc * np.arange(scans.shape[1])
def pts(i):
    r = scans[i].astype(float)
    ok = np.isfinite(r) & (r > 0.15) & (r < 3.0)
    a = ang[ok] + math.pi
    p = np.c_[0.22 + r[ok] * np.cos(a), r[ok] * np.sin(a)]
    return p

def icp(P, Q, th0=0.0, it=40):
    """aligne P sur Q (2D, point à point, rejet des appariements > 10 cm). Rend dtheta."""
    tree = cKDTree(Q)
    c, s = math.cos(th0), math.sin(th0)
    R = np.array([[c, -s], [s, c]]); tr = np.zeros(2)
    for k in range(it):
        Pt = P @ R.T + tr
        dist, j = tree.query(Pt)
        m = dist < (0.15 if k < 10 else 0.06)
        if m.sum() < 30:
            return float('nan'), 0
        a, b = Pt[m], Q[j[m]]
        ma, mb = a.mean(0), b.mean(0)
        H = (a - ma).T @ (b - mb)
        U, S, Vt = np.linalg.svd(H)
        Ri = Vt.T @ U.T
        if np.linalg.det(Ri) < 0:
            Vt[1] *= -1; Ri = Vt.T @ U.T
        R = Ri @ R; tr = Ri @ tr + (mb - Ri @ ma)
    return math.atan2(R[1, 0], R[0, 0]), int(m.sum())

# braquage commandé reconstruit depuis /cmd_vel (comme pico_bridge.cmd_cb)
tc = cmd[:, 0]; dl = np.zeros(len(cmd)); last = 0.0
for k, (t, v, w) in enumerate(cmd):
    if abs(v) >= 1e-3:
        last = min(max(math.atan(L * w / v), CAL_RAD[0]), CAL_RAD[1])
    dl[k] = last
def delta_at(t):
    k = np.searchsorted(tc, t, 'right') - 1
    return dl[np.clip(k, 0, None)]

tw = wheel[:, 0]; vw = 0.5 * (wheel[:, 1] + wheel[:, 2])
def yaw_odom_replay(t0, t1, delay):
    m = (tw > t0) & (tw <= t1)
    idx = np.where(m)[0]
    if len(idx) == 0: return 0.0
    dt = np.diff(tw[np.r_[idx[0]-1, idx]])
    return float(np.sum(vw[idx] * np.tan(delta_at(tw[idx] - delay)) / L * dt))

to = odom[:, 0]; yo = np.unwrap(odom[:, 3])
def yaw_odom_rec(t0, t1):
    return float(np.interp(t1, to, yo) - np.interp(t0, to, yo))

# fenêtres PRESTEER (états successifs)
pre = etat == 'PRESTEER'
starts = np.where(pre & ~np.r_[False, pre[:-1]])[0]
ends = np.where(pre & ~np.r_[pre[1:], False])[0]
rows = []
for a, b in zip(starts, ends):
    t0 = tdb[a] - 0.15; t1 = tdb[b] + 0.6     # marge : la voiture finit de rouler
    i0 = np.searchsorted(st, t0) - 1; i1 = np.searchsorted(st, t1)
    if i0 < 0 or i1 >= len(st): continue
    T0, T1 = st[i0], st[i1]
    rec = yaw_odom_rec(T0, T1)
    th, n = icp(pts(i1), pts(i0), th0=0.0)   # pose de i1 dans le repère de i0
    rows.append((T0, T1, math.degrees(th), math.degrees(rec),
                 math.degrees(yaw_odom_replay(T0, T1, 0.0)),
                 math.degrees(yaw_odom_replay(T0, T1, 0.17)), n))
R = np.array(rows)
ok = np.isfinite(R[:, 2])
print(f'fenêtres PRESTEER : {len(R)} (ICP valide {ok.sum()})')
print(f'somme ICP (vrai)         : {R[ok,2].sum():+8.1f} deg')
print(f'somme odom enregistrée   : {R[ok,3].sum():+8.1f} deg')
print(f'somme odom rejouée 0 s   : {R[ok,4].sum():+8.1f} deg  (contrôle du rejeu)')
print(f'somme odom rejouée 0,17 s: {R[ok,5].sum():+8.1f} deg')
sgn = np.sign(R[ok, 2]) != np.sign(R[ok, 3])
big = np.abs(R[ok, 2]) > 2
print(f'signe opposé ICP/odom enregistrée : {np.sum(sgn & big)} / {np.sum(big)} fenêtres où |ICP|>2 deg')
print('exemples (t0 rel, dur, ICP, odom_rec, rejeu0, rejeu0.17):')
for r in R[ok][:8]:
    print(f'  {r[0]-st[0]:7.1f} {r[1]-r[0]:4.2f}  {r[2]:+6.1f} {r[3]:+6.1f} {r[4]:+6.1f} {r[5]:+6.1f}')
# contrôle global : rotation ICP en chaîne sur toute la conduite, un scan sur 3
tot = 0.0; prev = None; nbad = 0
act = np.where((st >= tdb[0]) & (st <= tdb[-1]))[0][::3]
for i in act:
    if prev is not None:
        th, n = icp(pts(i), pts(prev), th0=yaw_odom_rec(st[prev], st[i]))
        if np.isfinite(th): tot += th
        else: nbad += 1
    prev = i
print(f'chaîne ICP sur la conduite : {math.degrees(tot)/360:+.3f} tours ({nbad} échecs) ; '
      f'odom enregistrée {(yaw_odom_rec(st[act[0]], st[act[-1]]))/2/math.pi:+.3f} tours')
