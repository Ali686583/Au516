"""Étape 4 : cartes avant / après et métriques.
Cartes reconstruites avec la MÊME règle d'occupation (façon Karto : impacts/passages > 0,1, cases 2,5 cm,
rayons <= 3 m), scans de l'activation à l'arrêt (1 sur 2) :
  - slam_toolbox : poses TF map->base_link enregistrées (+ la carte /map finale réelle pour l'affichage)
  - odométrie actuelle : poses TF odom->base_link enregistrées, scans bruts
  - odométrie corrigée : table d'odométrie + retard 0,17 s, calage 0,06 s, scans redressés (deskew)
  - méthode LiDAR : SLAM numpy (front-end + boucles + graphe), mêmes scans redressés
Métriques : cases occupées ; cohérence entre tours (part des points des tours 2..7 à < 5 cm du nuage du tour 1) ;
orientation de l'axe principal de chaque tour (le rectangle doit garder la même orientation)."""
import json
import numpy as np
from scipy.spatial import cKDTree
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from lib_synth import *

r = load()
ts = r['scan_t']
t = ts - r['t_act']
D = np.load(OUT + '/poses_lidar.npz')
TAU = float(D['tau'])
od = dict(np.load(OUT + '/odom_corrigee.npz'))
pts_c = prepare_scans(r, od, tau=TAU, deskew=True, rmin=0.15, rmax=5.0)
pts_raw = prepare_scans(r, None, deskew=False, rmin=0.15, rmax=5.0)
methods = {
    'slam_toolbox': (r['slam'][:, 1:4], pts_raw),
    'odom_actuelle': (r['odompose'][:, 1:4], pts_raw),
    'odom_corrigee': (D['odo_c'], pts_c),
    'lidar_slam': (D['lidar_slam'], pts_c),
}
act = np.where((t >= 0) & (t <= 240.6))[0]
sel = act[::2]

# tours : passages au plus près de la pose de départ (poses de la méthode LiDAR = référence)
PL = D['lidar_slam']
k_start = act[np.searchsorted(t[act], 1.0)]
dd = np.hypot(PL[:, 0] - PL[k_start, 0], PL[:, 1] - PL[k_start, 1])
starts = [k_start]
for k in act:
    if t[k] - t[starts[-1]] > 20 and dd[k] < 0.25:
        win = act[(t[act] >= t[k]) & (t[act] <= t[k] + 3)]
        starts.append(int(win[np.argmin(dd[win])]))
starts = sorted(set(starts))
starts = [s for i, s in enumerate(starts) if i == 0 or t[s] - t[starts[i - 1]] > 20]
lap_t = [float(t[s]) for s in starts]
print('début des tours (s) :', np.round(lap_t, 1), ' périodes :', np.round(np.diff(lap_t), 1))
lap_of = np.searchsorted(np.array(starts), np.arange(len(t)), side='right') - 1  # -1 avant le départ

res = {'debut_tours_s': lap_t}
grids = {}
for name, (P, pts) in methods.items():
    g, (ox, oy), hits, passes = cm.occupancy([pts[k] for k in sel], P[sel], res=0.025, max_range=3.0, step=0.02,
                                             min_pass=2, occ_thr=0.1)
    grids[name] = (g, ox, oy)
    # nuages par tour (points <= 1,5 m du lidar : gaines surtout)
    clouds = {}
    for L in range(0, len(starts)):
        ks = [k for k in sel if lap_of[k] == L]
        if not ks:
            continue
        Q = []
        for k in ks:
            p = pts[k]
            p = p[np.hypot(p[:, 0] - 0.22, p[:, 1]) <= 1.5]
            Q.append(cm.transform(P[k], p))
        clouds[L] = cm.voxel(np.vstack(Q), 0.02)
    tree = cKDTree(clouds[0])
    coh = {}
    for L, C in clouds.items():
        if L == 0:
            continue
        d, _ = tree.query(C)
        coh[L + 1] = float(np.mean(d < 0.05))
    ang = {}
    for L, C in clouds.items():
        X = C - C.mean(0)
        w, V = np.linalg.eigh(X.T @ X)
        a = np.degrees(np.arctan2(V[1, 1], V[0, 1])) % 180
        ang[L + 1] = float(a)
    a = np.array(list(ang.values()))
    a = np.degrees(np.unwrap(np.radians(a) * 2) / 2)  # axe modulo 180°
    res[name] = dict(cases_occupees=int((g == 100).sum()), cases_connues=int((g >= 0).sum()),
                     coherence_vs_tour1=coh, coherence_moy=float(np.mean(list(coh.values()))),
                     axe_par_tour_deg=dict(zip(ang.keys(), a.round(1).tolist())),
                     axe_ecart_max_deg=float(a.max() - a.min()))
    print('%-15s occupées %5d | cohérence tours 2.. vs tour 1 : %s (moy %.2f) | axe : %s (écart %.1f°)' % (
        name, res[name]['cases_occupees'], ' '.join('%.2f' % v for v in coh.values()), res[name]['coherence_moy'],
        ' '.join('%.0f' % v for v in a), res[name]['axe_ecart_max_deg']))

# carte /map réelle de slam_toolbox (dernière sauvegarde)
M = np.load(r['maps'][-1])
gs = M['grid']
res['slam_toolbox_map_reelle'] = dict(cases_occupees=int((gs == 100).sum()), cases_connues=int((gs >= 0).sum()),
                                      t_rel=float(M['t'] - r['t_act']))
print('/map réelle : occupées %d, connues %d (t=%.1f s)' % (res['slam_toolbox_map_reelle']['cases_occupees'],
                                                             res['slam_toolbox_map_reelle']['cases_connues'], M['t'] - r['t_act']))
np.savez(OUT + '/grilles.npz', **{k + '_g': v[0] for k, v in grids.items()},
         **{k + '_o': np.array(v[1:]) for k, v in grids.items()})
json.dump(res, open(OUT + '/s4_cartes.json', 'w'), indent=1, default=float)
