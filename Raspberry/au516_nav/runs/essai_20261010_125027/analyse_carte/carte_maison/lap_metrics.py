"""Métriques par tour : orientation du rectangle de la piste, dispersion des murs par rapport au tour 1.
Usage : lap_metrics.py fichier1.npz ..."""
import sys, math, json, numpy as np
from scipy.spatial import cKDTree  # analyse hors ligne seulement
from common import *

LAPS = [3.0, 33.6, 64.0, 94.0, 124.6, 155.6, 185.4, 218.1, 240.3]

def lap_points(P, S, ks, step=2):
    return np.vstack([cm.transform(P[k], S[k]) for k in ks[::step]])

def orientation(W, center, rad=2.2):
    """Axe principal (deg, mod 180) des points de la piste (dans un disque autour du centre)."""
    d = W - center
    m = np.hypot(d[:, 0], d[:, 1]) < rad
    C = np.cov(d[m].T)
    ev, V = np.linalg.eigh(C)
    v = V[:, 1]
    return math.degrees(math.atan2(v[1], v[0])) % 180.0, math.sqrt(ev[1] / ev[0])

def run(name, P, S, t):
    res = []
    W1 = None
    for L in range(len(LAPS) - 1):
        ks = np.where((t >= LAPS[L]) & (t < LAPS[L + 1]))[0]
        W = lap_points(P, S, ks)
        c = P[ks, :2].mean(0)
        ang, elong = orientation(W, c)
        row = dict(tour=L + 1, orient_deg=ang, allong=elong)
        if W1 is None:
            W1, tree, c1 = W, cKDTree(W), c
        else:
            dd, _ = tree.query(W)
            near = np.hypot(*(W - c).T) < 2.2
            row['disp_med_cm'] = float(100 * np.median(dd[near]))
            row['disp_p90_cm'] = float(100 * np.percentile(dd[near], 90))
            row['frac_5cm'] = float(np.mean(dd[near] < 0.05))
        res.append(row)
    o = np.array([x['orient_deg'] for x in res])
    o = np.degrees(np.unwrap(np.radians(o) * 2) / 2)
    print('%-28s orientation par tour : %s  (écart max-min %.1f deg)' % (name, ' '.join('%.1f' % v for v in o), o.max() - o.min()))
    print('%-28s dispersion murs / tour 1 (médiane cm) : %s ; part des points à < 5 cm : %s' % ('', ' '.join('%.1f' % x['disp_med_cm'] for x in res[1:]), ' '.join('%.2f' % x['frac_5cm'] for x in res[1:])))
    return res

if __name__ == '__main__':
    r = load(); t = r['scan_t'] - r['t_act']
    S1 = prepare(r, deskew_order=-1); S0 = prepare(r, deskew_order=0)
    out = {}
    out['odometrie'] = run('odometrie', r['odompose'][:, 1:4], S0, t)
    out['slam_toolbox'] = run('slam_toolbox', r['slam'][:, 1:4], S0, t)
    for f in sys.argv[1:]:
        out[f] = run(f, np.load(f)['P'], S1, t)
    json.dump(out, open('metriques_tours.json', 'w'), indent=1, ensure_ascii=False)
