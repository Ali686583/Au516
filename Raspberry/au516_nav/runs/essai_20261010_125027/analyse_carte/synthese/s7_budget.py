"""Étape 7 : budget de l'erreur de cap par état du navigateur (DRIVE / REVERSE / PRESTEER / RECOVER).
Référence = cap de la méthode LiDAR (SLAM numpy avec boucles, |err| médiane 0,9° aux repassages).
Erreur d'un estimateur sur un pas k-1 -> k = (Δcap estimateur - Δcap référence), cumulée par état."""
import json
import numpy as np
from lib_synth import *

r = load()
ts = r['scan_t']
t = ts - r['t_act']
D = np.load(OUT + '/poses_lidar.npz')
ref = np.unwrap(D['lidar_slam'][:, 2])
dbg_t = np.array([d['t'] for d in r['debug']])
dbg_s = np.array([d.get('etat', '?') for d in r['debug']])
j = np.clip(np.searchsorted(dbg_t, ts, side='right') - 1, 0, len(dbg_t) - 1)
state = dbg_s[j]
act = (t > 0.1) & (t <= 240.6)
ests = {'odometrie_actuelle': r['odompose'][:, 1:4], 'slam_toolbox': r['slam'][:, 1:4],
        'odometrie_corrigee': D['odo_c'], 'retard_seul': None, 'table_seule': None}
odr = replay_odom(r, delay=0.15)
ests['retard_seul'] = poses_at(odr, ts - 0.06)
odt = replay_odom(r, odo_us=ODO_US, odo_rad=ODO_RAD)
ests['table_seule'] = poses_at(odt, ts - 0.06)
dref = np.r_[0, np.diff(ref)]
n_laps = abs(ref[act][-1] - ref[act][0]) / (2 * np.pi)
print('tours (référence LiDAR) : %.2f' % n_laps)
out = {}
for nm, E in ests.items():
    y = np.unwrap(E[:, 2])
    e = np.degrees(np.r_[0, np.diff(y)] - dref)
    row = {}
    for s in ['DRIVE', 'REVERSE', 'PRESTEER', 'RECOVER']:
        m = act & (state == s)
        row[s] = float(e[m].sum())
    row['total'] = float(e[act].sum())
    out[nm] = row
    print('%-20s ' % nm + ' | '.join('%s %+7.1f° (%+5.1f°/tour)' % (k, v, v / n_laps) for k, v in row.items()))
for s in ['DRIVE', 'REVERSE', 'PRESTEER', 'RECOVER']:
    m = act & (state == s)
    print('durée %-9s %6.1f s ; rotation vraie %+7.1f°' % (s, 0.1 * m.sum(), np.degrees(dref[m].sum())))
json.dump(dict(budget=out, tours=n_laps), open(OUT + '/s7_budget.json', 'w'), indent=1)
