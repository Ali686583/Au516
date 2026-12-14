"""Variante « rapide » de la localisation tour 2 (Gauss-Newton direct, recherche corrélative seulement si besoin)."""
import json
import time
import numpy as np
from lib_synth import *

TAU = 0.06
r = load(); ts = r['scan_t']; t = ts - r['t_act']; N = len(ts)
od = dict(np.load(OUT + '/odom_corrigee.npz'))
odo_c = poses_at(od, ts - TAU)
pts = prepare_scans(r, od, tau=TAU, deskew=True, rmin=0.15, rmax=5.0)
D = np.load(OUT + '/poses_lidar.npz')
P0 = D['epreuve_tour1_loc']
M1 = np.load(OUT + '/carte_tour1_pts.npz')['M1']
k_end = int(np.searchsorted(t, 31.0))
out = {}
for name, kw in [('loc_ref', {}), ('loc_rapide', dict(fast_score=0.85, gn_iters=6))]:
    L = cm.Localizer(M1, P0[k_end - 1], **kw)
    L.prev_odom = odo_c[k_end - 1]
    P = P0.copy()
    for k in range(k_end, N):
        P[k], _ = L.step(pts[k], odo_c[k])
    tm = np.array(L.timing) * 1000
    e = evaluate(P)
    out[name] = dict(ms_med=float(np.median(tm)), ms_p95=float(np.percentile(tm, 95)), ms_max=float(tm.max()),
                     n_wide=L.n_wide, **{k: v for k, v in e.items() if k not in ('eh', 'ep', 'n', 'tk', 'par_tour')})
    print(name, 'ms med %.2f p95 %.2f max %.1f wide %d | %s' % (out[name]['ms_med'], out[name]['ms_p95'], out[name]['ms_max'], L.n_wide, fmt(e)))
json.dump(out, open(OUT + '/s3b_loc.json', 'w'), indent=1)
