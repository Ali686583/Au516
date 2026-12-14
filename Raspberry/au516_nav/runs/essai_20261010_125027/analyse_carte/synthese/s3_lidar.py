"""Étape 3 : méthode LiDAR (carte_maison.py, numpy seul) sur les scans corrigés (filtre carrosserie, portée 5 m,
deskew avec v encodeurs + w odométrie corrigée, calage tau = 0,06 s), amorcée par l'odométrie corrigée.
Variantes : (1) front-end seul ; (2) SLAM complet (boucles + graphe) ; (3) épreuve : carte du tour 1 figée (front-end,
sans boucle) puis localisation sur cette carte ; (4) témoin : SLAM complet amorcé par l'odométrie ACTUELLE."""
import json
import time
import numpy as np
from lib_synth import *

TAU = 0.06
r = load()
ts = r['scan_t']
t = ts - r['t_act']
N = len(ts)
od = dict(np.load(OUT + '/odom_corrigee.npz'))
odo_c = poses_at(od, ts - TAU)
odo_raw = r['odompose'][:, 1:4]
t0 = time.perf_counter()
pts = prepare_scans(r, od, tau=TAU, deskew=True, rmin=0.15, rmax=5.0)
t_prep = (time.perf_counter() - t0) / N
res = {'prep_ms_par_scan_pc': 1000 * t_prep}
print('préparation scans : %.3f ms/scan (PC)' % (1000 * t_prep))


def run_slam(odo, loops=True, kmax=N, name=''):
    S = cm.Slam(lc_every=3 if loops else 10 ** 9, optimize_every=1)
    S.fe.pose = odo[0].copy()
    Pfe = np.zeros((N, 3)); kf_of = np.full(N, -1); tt = []
    for k in range(kmax):
        a = time.perf_counter()
        S.step(k, t[k], pts[k], odo[k])
        tt.append(time.perf_counter() - a)
        Pfe[k] = S.fe.pose; kf_of[k] = len(S.fe.kf) - 1
    if loops:
        S.optimize(iters=20)
    P = S.scan_poses(kf_of[:kmax], Pfe[:kmax]) if loops else Pfe[:kmax].copy()
    tt = np.array(tt) * 1000
    info = dict(ms_med=float(np.median(tt)), ms_p95=float(np.percentile(tt, 95)), ms_max=float(tt.max()),
                n_kf=len(S.fe.kf), n_boucles=len(S.loops),
                t_opt_med_ms=float(1000 * np.median(S.t_opt)) if S.t_opt else 0.0,
                t_opt_max_ms=float(1000 * np.max(S.t_opt)) if S.t_opt else 0.0)
    print(name, info)
    return P, Pfe, S, info


ests = {}
P, Pfe, S, info = run_slam(odo_c, loops=False, name='front-end seul')
ests['lidar_frontend'] = P; res['lidar_frontend'] = info
P, Pfe, S_full, info = run_slam(odo_c, loops=True, name='SLAM complet')
ests['lidar_slam'] = P; res['lidar_slam'] = info
np.savez(OUT + '/slam_nodes.npz', nodes=np.array(S_full.nodes), kf_i=np.array([k['i'] for k in S_full.fe.kf]))
P, _, _, info = run_slam(odo_raw, loops=True, name='SLAM complet, odométrie actuelle')
ests['lidar_slam_odom_actuelle'] = P; res['lidar_slam_odom_actuelle'] = info

# ---- épreuve : tour 1 (front-end, sans boucle) puis localisation sur la carte figée
T_END1 = 31.0  # le tour 1 se referme vers 30,5 s après l'activation
k_end = int(np.searchsorted(t, T_END1))
S1 = cm.Slam(lc_every=10 ** 9)
S1.fe.pose = odo_c[0].copy()
P1 = np.zeros((N, 3))
for k in range(k_end):
    S1.step(k, t[k], pts[k], odo_c[k]); P1[k] = S1.fe.pose
a = time.perf_counter()
M1 = np.vstack([cm.transform(kf['pose'], kf['pts']) for kf in S1.fe.kf if t[kf['i']] > -0.5])
L = cm.Localizer(M1, P1[k_end - 1])
t_field = time.perf_counter() - a
L.prev_odom = odo_c[k_end - 1]
SC = np.full(N, np.nan)
for k in range(k_end, N):
    P1[k], SC[k] = L.step(pts[k], odo_c[k])
tm = np.array(L.timing) * 1000
res['epreuve_carte_tour1_localisation'] = dict(ms_med=float(np.median(tm)), ms_p95=float(np.percentile(tm, 95)),
                                               ms_max=float(tm.max()), n_recherche_large=L.n_wide,
                                               t_champ_ms=1000 * t_field,
                                               score_med=float(np.nanmedian(SC[k_end:])),
                                               score_p5=float(np.nanpercentile(SC[k_end:], 5)))
print('épreuve', res['epreuve_carte_tour1_localisation'])
ests['epreuve_tour1+loc'] = P1
np.savez(OUT + '/carte_tour1_pts.npz', M1=M1)

for name, E in ests.items():
    e = evaluate(E)
    res[name].update({k: v for k, v in e.items() if k not in ('eh', 'ep', 'n', 'tk')}) if name in res else None
    if name == 'epreuve_tour1+loc':
        res['epreuve_carte_tour1_localisation'].update({k: v for k, v in e.items() if k not in ('eh', 'ep', 'n', 'tk')})
    print('%-28s %s' % (name, fmt(e)))
np.savez(OUT + '/poses_lidar.npz', **{k.replace('+', '_'): v for k, v in ests.items()}, odo_c=odo_c, tau=TAU)
json.dump(res, open(OUT + '/s3_lidar.json', 'w'), indent=1, default=float)
