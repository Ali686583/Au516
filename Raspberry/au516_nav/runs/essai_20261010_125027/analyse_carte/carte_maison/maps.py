"""Cartes d'occupation (même moteur pour toutes les trajectoires) + métriques de netteté.
Usage : maps.py slam_m1.npz"""
import sys, math, time, numpy as np, json
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
from common import *

r = load(); t = r['scan_t'] - r['t_act']
pts = prepare(r, deskew_order=-1)
pts0 = prepare(r, deskew_order=0)
mine = np.load(sys.argv[1])['P']
fe = np.load('fe_m1.npz')['P']
loc = np.load('loc_ref.npz')['P']
sources = {'maison (boucles + graphe)': (mine, pts), 'maison front-end seul': (fe, pts),
           'maison carte tour 1 + localisation': (loc, pts),
           'slam_toolbox (poses TF)': (r['slam'][:, 1:4], pts0), 'odometrie roues': (r['odompose'][:, 1:4], pts0)}
act = t >= -1.0  # depuis l'activation
B = ((-3.0, -3.5), (3.5, 2.5))

def metrics(grid, hits=None, passes=None, res=0.025, center=None):
    known = grid >= 0
    occ = grid == 100
    m = dict(occ_cells=int(occ.sum()), known_cells=int(known.sum()), frac_occ=float(occ.sum() / max(known.sum(), 1)),
             occ_area_m2=float(occ.sum() * res * res))
    # périmètre occupé/non-occupé (arêtes de cases) -> épaisseur moyenne 2A/P
    o = occ.astype(np.int8)
    per = np.sum(o[1:, :] != o[:-1, :]) + np.sum(o[:, 1:] != o[:, :-1])
    m['thick_2A_P_cm'] = float(100 * 2 * occ.sum() * res / max(per, 1))
    if hits is not None:
        p = np.where(passes > 0, hits / np.maximum(passes, 1), np.nan)
        kk = passes >= 2
        pp = np.clip(p[kk], 1e-3, 1 - 1e-3)
        Hc = -(pp * np.log2(pp) + (1 - pp) * np.log2(1 - pp))
        m['entropie_moy_bits'] = float(Hc.mean())
        m['entropie_tot_bits'] = float(Hc.sum())
    return m

out = {}
grids = {}
fig, ax = plt.subplots(2, 4, figsize=(32, 15))
for a, (name, (P, S)) in zip(ax.ravel(), sources.items()):
    ks = np.where(act)[0]
    t0 = time.time()
    g, (ox, oy), h, p = cm.occupancy([S[k] for k in ks], P[ks], res=0.025, bounds=B, max_range=5.0, step=0.02)
    grids[name] = (g, ox, oy)
    out[name] = metrics(g, h, p)
    print(name, out[name], '%.1f s' % (time.time() - t0))
    img = np.where(g == 100, 0.0, np.where(g == 0, 1.0, 0.75))
    a.imshow(img, origin='lower', cmap='gray', extent=(ox, ox + g.shape[1] * 0.025, oy, oy + g.shape[0] * 0.025), interpolation='nearest')
    a.set_title('%s\nocc %.1f %%, entropie %.3f bit/case, epaisseur 2A/P %.1f cm' % (name, 100 * out[name]['frac_occ'], out[name]['entropie_moy_bits'], out[name]['thick_2A_P_cm']))
    a.set_xlim(-2.2, 2.6); a.set_ylim(-2.4, 1.4)
# carte finale slam_toolbox
d = np.load(r['maps'][-1])
g = d['grid']; ox, oy, res = float(d['ox']), float(d['oy']), float(d['res'])
out['slam_toolbox carte /map finale'] = metrics(g, res=res)
print('slam_toolbox /map finale', out['slam_toolbox carte /map finale'])
a = ax.ravel()[5]
img = np.where(g == 100, 0.0, np.where(g == 0, 1.0, 0.75))
a.imshow(img, origin='lower', cmap='gray', extent=(ox, ox + g.shape[1] * res, oy, oy + g.shape[0] * res), interpolation='nearest')
a.set_title('slam_toolbox /map finale (t+250 s)\nocc %.1f %%, epaisseur 2A/P %.1f cm' % (100 * out['slam_toolbox carte /map finale']['frac_occ'], out['slam_toolbox carte /map finale']['thick_2A_P_cm']))
a.set_xlim(-2.2, 2.6); a.set_ylim(-2.4, 1.4)
# trajectoire maison
a = ax.ravel()[6]
a.plot(mine[act, 0], mine[act, 1], 'b-', lw=0.4, label='maison')
a.plot(r['slam'][act, 1], r['slam'][act, 2], 'r-', lw=0.3, alpha=0.6, label='slam_toolbox')
a.set_aspect('equal'); a.legend(); a.grid(); a.set_title('trajectoires (base_link)')
a.set_xlim(-2.2, 2.6); a.set_ylim(-2.4, 1.4)
ax.ravel()[7].axis('off')
plt.tight_layout(); plt.savefig('cartes_comparaison.png', dpi=60)
np.savez('grids.npz', **{k.replace(' ', '_'): v[0] for k, v in grids.items()})
json.dump(out, open('metriques_cartes.json', 'w'), indent=1, ensure_ascii=False)
