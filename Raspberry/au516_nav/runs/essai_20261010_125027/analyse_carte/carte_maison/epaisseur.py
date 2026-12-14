"""Épaisseur équivalente des murs = aire occupée / longueur réelle des murs (squelette de la carte maison),
dans un disque de 2,2 m autour du centre de la piste de chaque carte."""
import numpy as np, json
from common import *

def zhang_suen(img):
    I = img.astype(np.uint8).copy()
    while True:
        changed = False
        for step in (0, 1):
            P = np.pad(I, 1)
            p2, p3, p4, p5 = P[:-2, 1:-1], P[:-2, 2:], P[1:-1, 2:], P[2:, 2:]
            p6, p7, p8, p9 = P[2:, 1:-1], P[2:, :-2], P[1:-1, :-2], P[:-2, :-2]
            nb = [p2, p3, p4, p5, p6, p7, p8, p9]
            B = sum(n.astype(int) for n in nb)
            seq = nb + [p2]
            A = sum(((seq[i] == 0) & (seq[i + 1] == 1)).astype(int) for i in range(8))
            if step == 0:
                c = (p2 * p4 * p6 == 0) & (p4 * p6 * p8 == 0)
            else:
                c = (p2 * p4 * p8 == 0) & (p2 * p6 * p8 == 0)
            rm = (I == 1) & (B >= 2) & (B <= 6) & (A == 1) & c
            if rm.any():
                I[rm] = 0; changed = True
        if not changed:
            return I

r = load(); t = r['scan_t'] - r['t_act']
G = np.load('grids.npz')
res = 0.025; ox, oy = -3.0, -3.5
srcs = {'maison_(boucles_+_graphe)': np.load('slam_cov.npz')['P'], 'maison_front-end_seul': np.load('fe_m1.npz')['P'],
        'maison_carte_tour_1_+_localisation': np.load('loc_ref.npz')['P'], 'slam_toolbox_(poses_TF)': r['slam'][:, 1:4],
        'odometrie_roues': r['odompose'][:, 1:4]}
act = (t > 0) & (t < 240)
out = {}
L_ref = None
for name, P in srcs.items():
    g = G[name]
    c = P[act, :2].mean(0)
    yy, xx = np.mgrid[0:g.shape[0], 0:g.shape[1]]
    X = ox + (xx + 0.5) * res; Y = oy + (yy + 0.5) * res
    mask = np.hypot(X - c[0], Y - c[1]) < 2.2
    occ = (g == 100) & mask
    sk = zhang_suen(occ)
    L = sk.sum() * res * 1.08
    if L_ref is None:
        L_ref = L
    A = occ.sum() * res * res
    out[name] = dict(aire_occ_m2=A, longueur_squelette_m=L, epaisseur_equiv_cm=100 * A / L_ref, epaisseur_propre_cm=100 * A / L)
    print('%-38s aire %.2f m2, squelette %.1f m, épaisseur équivalente (A/L_maison) %.1f cm, A/L propre %.1f cm' % (name, A, L, 100 * A / L_ref, 100 * A / L))
# carte /map finale slam_toolbox
d = np.load(r['maps'][-1]); g = d['grid']; gox, goy = float(d['ox']), float(d['oy'])
yy, xx = np.mgrid[0:g.shape[0], 0:g.shape[1]]
X = gox + (xx + 0.5) * res; Y = goy + (yy + 0.5) * res
c = r['slam'][act, 1:3].mean(0)
occ = (g == 100) & (np.hypot(X - c[0], Y - c[1]) < 2.2)
sk = zhang_suen(occ); L = sk.sum() * res * 1.08; A = occ.sum() * res * res
out['slam_toolbox_/map_finale'] = dict(aire_occ_m2=A, longueur_squelette_m=L, epaisseur_equiv_cm=100 * A / L_ref, epaisseur_propre_cm=100 * A / L)
print('%-38s aire %.2f m2, squelette %.1f m, épaisseur équivalente (A/L_maison) %.1f cm, A/L propre %.1f cm' % ('slam_toolbox /map finale', A, L, 100 * A / L_ref, 100 * A / L))
json.dump(out, open('epaisseur.json', 'w'), indent=1)
