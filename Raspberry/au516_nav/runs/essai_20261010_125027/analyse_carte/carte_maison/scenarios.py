"""Scénarios embarqués : (a) correction de la carte à la fin du tour 1, (b) localisation tours 2+ sur la
carte du tour 1. Temps CPU mesurés mono-thread sur PC ; facteur Pi mesuré par calib_cpu.py."""
import sys, time, math, json, numpy as np
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
from common import *
from eval_truth import evaluate
PI_FACTOR = 8.5
r = load(); t = r['scan_t'] - r['t_act']
pts = prepare(r, deskew_order=-1)
odo = r['odompose'][:, 1:4]
T_END1 = float(sys.argv[1]) if len(sys.argv) > 1 else 34.0  # fin du tour 1 + ~3 s de recouvrement
res = {}
# ---------------------------------------------------------------- (a) tour 1
S = cm.Slam(lc_every=10**9)  # pas de boucle en ligne pendant le tour 1 : tout au franchissement de la ligne
k_end = int(np.searchsorted(t, T_END1))
Pfe = np.zeros((len(t), 3)); kf_of = np.full(len(t), -1); tt = []
for k in range(k_end):
    a = time.perf_counter()
    S.step(k, t[k], pts[k], odo[k])
    tt.append(time.perf_counter() - a)
    Pfe[k] = S.fe.pose; kf_of[k] = len(S.fe.kf) - 1
tt = np.array(tt) * 1000
fe_end = np.array(S.nodes[-1]).copy()
M1_fe = cm.map_points(S)  # carte du tour 1 SANS correction (front-end seul)
a = time.perf_counter()
# fermeture : chaque keyframe des 4 dernières secondes contre les keyframes de plus de 15 s
T = np.array(S.times)
last = [k for k in range(len(S.nodes)) if T[k] > T[-1] - 4.0]
n_try = 0
for k in last:
    S._try_loops(k); n_try += 1
t_lc = time.perf_counter() - a
a = time.perf_counter(); S.optimize(iters=20); t_opt = time.perf_counter() - a
a = time.perf_counter()
M1 = cm.map_points(S)
loc_field_t0 = time.perf_counter()
g, (ox, oy), h, p = cm.occupancy([pts[k] for k in range(k_end) if t[k] > -1], S.scan_poses(kf_of[:k_end], Pfe[:k_end])[t[:k_end] > -1], res=0.025, max_range=5.0, step=0.02)
t_map = time.perf_counter() - a
a = time.perf_counter()
gk, _, _, _ = cm.occupancy([S.fe.kf[k]['pts'] for k in range(len(S.nodes))], np.array(S.nodes), res=0.025, max_range=5.0, step=0.02)
t_map_kf = time.perf_counter() - a
a = time.perf_counter(); Ftmp = cm.make_field(M1, coarse=True); t_field = time.perf_counter() - a
corr = cm.between(fe_end, S.nodes[-1])
res['a'] = dict(n_scans=k_end, n_kf=len(S.nodes), n_boucles=len(S.loops), essais=n_try,
                fe_ms_med=float(np.median(tt)), fe_ms_moy=float(tt.mean()), fe_ms_p95=float(np.percentile(tt, 95)),
                t_boucles_s=t_lc, t_optim_s=t_opt, t_carte_s=t_map,
                t_carte_keyframes_s=t_map_kf, t_champ_localisation_s=t_field,
                total_franchissement_s_pc=t_lc + t_opt + t_map,
                total_franchissement_kf_s_pc=t_lc + t_opt + t_map_kf + t_field,
                total_franchissement_kf_s_pi_estime=PI_FACTOR * (t_lc + t_opt + t_map_kf + t_field),
                total_franchissement_s_pi_estime=PI_FACTOR * (t_lc + t_opt + t_map),
                correction_fin_tour_cm=float(100 * math.hypot(corr[0], corr[1])), correction_fin_tour_deg=float(math.degrees(corr[2])))
print('(a)', json.dumps(res['a'], indent=1))
P1 = S.scan_poses(kf_of[:k_end], Pfe[:k_end])
# lot complet hors ligne (front-end + boucles + graphe) sur le tour 1 bufferisé
a = time.perf_counter()
S2 = cm.Slam()
for k in range(k_end):
    S2.step(k, t[k], pts[k], odo[k])
S2.optimize(iters=20)
res['a']['lot_complet_tour1_s_pc'] = time.perf_counter() - a
res['a']['lot_complet_tour1_s_pi_estime'] = PI_FACTOR * res['a']['lot_complet_tour1_s_pc']
print('lot complet tour 1 : %.2f s PC' % res['a']['lot_complet_tour1_s_pc'])
# comparaison au SLAM complet (meilleure estimation, 7,8 tours, ~40 boucles)
best = np.load('slam_m1.npz')['P']
ks = np.where(t[:k_end] > -1)[0]
dpos = np.hypot(P1[ks, 0] - best[ks, 0], P1[ks, 1] - best[ks, 1]); dth = np.degrees(np.abs(cm.wrap(P1[ks, 2] - best[ks, 2])))
dposfe = np.hypot(Pfe[ks, 0] - best[ks, 0], Pfe[ks, 1] - best[ks, 1]); dthfe = np.degrees(np.abs(cm.wrap(Pfe[ks, 2] - best[ks, 2])))
res['a']['ecart_vs_slam_complet'] = dict(pos_med_cm=float(100 * np.median(dpos)), pos_max_cm=float(100 * dpos.max()), cap_med_deg=float(np.median(dth)), cap_max_deg=float(dth.max()),
                                         fe_seul_pos_max_cm=float(100 * dposfe.max()), fe_seul_cap_max_deg=float(dthfe.max()))
print('écart carte tour 1 / SLAM complet', res['a']['ecart_vs_slam_complet'])
np.savez('carte_tour1.npz', grid=g, ox=ox, oy=oy, res=0.025, pts=M1)
# ---------------------------------------------------------------- (b) localisation
for name, kw, MP in [('loc_ref', {}, M1), ('loc_rapide', dict(fast_score=0.85, gn_iters=6), M1), ('loc_carte_non_corrigee', {}, M1_fe)]:
    L = cm.Localizer(MP, (P1 if MP is M1 else Pfe[:k_end])[k_end - 1], **kw)
    L.prev_odom = odo[k_end - 1]
    P = (P1 if MP is M1 else Pfe[:k_end]).copy(); P = np.vstack([P, np.zeros((len(t) - k_end, 3))]); SC = np.full(len(t), np.nan)
    for k in range(k_end, len(t)):
        P[k], SC[k] = L.step(pts[k], odo[k])
    tm = np.array(L.timing) * 1000
    A = np.load('truth.npy')
    _, eh, ep = evaluate(P, A, t)
    n = A[:, 2]
    act = t[k_end:] < 240.5
    res[name] = dict(ms_med=float(np.median(tm)), ms_moy=float(tm.mean()), ms_p95=float(np.percentile(tm, 95)), ms_max=float(tm.max()),
                     ms_med_pi_estime=PI_FACTOR * float(np.median(tm)), ms_p95_pi_estime=PI_FACTOR * float(np.percentile(tm, 95)),
                     n_recherche_large=L.n_wide, score_med=float(np.nanmedian(SC[k_end:][act])), score_p5=float(np.nanpercentile(SC[k_end:][act], 5)),
                     cap_err_med_deg=float(np.median(np.abs(eh))), cap_err_p95_deg=float(np.percentile(np.abs(eh), 95)), cap_pente_deg_tour=float(np.polyfit(n, eh, 1)[0]),
                     pos_err_med_cm=float(100 * np.median(ep)), pos_err_p90_cm=float(100 * np.percentile(ep, 90)))
    print(name, json.dumps(res[name], indent=1))
    np.savez('%s.npz' % name, P=P, SC=SC)
json.dump(res, open('scenarios.json', 'w'), indent=1)
