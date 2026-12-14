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

