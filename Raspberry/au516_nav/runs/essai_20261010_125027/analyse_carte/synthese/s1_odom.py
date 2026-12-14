"""Étape 1 : odométrie corrigée. Vérifie la reconstruction (rejoue = /odom enregistrée), puis compare les variantes
à la vérité des repassages (truth_fine, 292 paires indépendantes)."""
import json
import numpy as np
from lib_synth import *

r = load()
ts = r['scan_t']
t_rel = ts - r['t_act']
P = pulses_from_cmd(r)
print('impulsions distinctes :', np.unique(P[:, 2]))
# 1) contrôle : rejouer l'ancienne odométrie
od0 = replay_odom(r)
o = r['odom']
dy = np.degrees(np.abs(wrap(od0['yaw'] - o[:, 3])))
mov = np.abs(o[:, 4]) > 0.02
dw = np.abs(od0['w'] - o[:, 5])
print('contrôle rejeu odométrie actuelle : |w rejoué - w publié| < 1e-3 rad/s dans %.2f %% des échantillons en mouvement ; '
      'écart de cap final %.2f°, max %.2f°' % (100 * np.mean(dw[mov] < 1e-3), dy[-1], dy.max()))

res = {}
ests = {}
ests['odom_enregistree'] = r['odompose'][:, 1:4].copy()
ests['slam_toolbox'] = r['slam'][:, 1:4].copy()
variants = {
    'odom_rejouee_actuelle': dict(),
    'table_seule': dict(odo_us=ODO_US, odo_rad=ODO_RAD),
    'retard_0.15_seul': dict(delay=0.15),
    'table+retard_0.15': dict(odo_us=ODO_US, odo_rad=ODO_RAD, delay=0.15),
    'table+retard_0.17': dict(odo_us=ODO_US, odo_rad=ODO_RAD, delay=0.17),
    'table+retard_0.20': dict(odo_us=ODO_US, odo_rad=ODO_RAD, delay=0.20),
    'gain1.067+retard0.16(lidar_temps)': dict(delay=0.16, gain=1.067),
}
ODS = {}
for name, kw in variants.items():
    od = replay_odom(r, **kw)
    ODS[name] = od
    for tau in ([0.0, 0.05, 0.075] if name == 'table+retard_0.17' else [0.075]):
        ests['%s@tau%.3f' % (name, tau)] = poses_at(od, ts - tau)
for name, E in ests.items():
    e = evaluate(E)
    res[name] = {k: v for k, v in e.items() if k not in ('eh', 'ep', 'n', 'tk')}
    print('%-40s %s' % (name, fmt(e)))
# cap total sur la partie conduite (activation -> arrêt à ~240,6 s)
ka, kb = np.searchsorted(t_rel, 0.0), np.searchsorted(t_rel, 240.6)
for name in ['odom_enregistree', 'slam_toolbox', 'table+retard_0.17@tau0.075']:
    y = np.unwrap(ests[name][:, 2])
    print('cap total %-30s : %.3f tours' % (name, (y[kb] - y[ka]) / 2 / np.pi))
# validation par moitiés (paires dont le scan de référence ET le repassage sont dans la même moitié)
R = TRUTH
half = 120.0
for nm in ['odom_enregistree', 'table+retard_0.15@tau0.075', 'table+retard_0.17@tau0.075', 'table+retard_0.20@tau0.075']:
    E = ests[nm]
    out = []
    for lo, hi in [(-1, half), (half, 1e9)]:
        tk = t_rel[R[:, 1].astype(int)]
        m = (tk >= lo) & (tk < hi)
        if m.sum() > 10:
            e = evaluate(E, R[m])
            out.append('%+.1f°/tour (n=%d)' % (e['pente'], m.sum()))
    print('  moitiés %-30s : %s' % (nm, ' | '.join(out)))
np.savez(OUT + '/odom_corrigee.npz', **{k: v for k, v in ODS['table+retard_0.17'].items()})
json.dump(res, open(OUT + '/s1_odom.json', 'w'), indent=1, default=float)
