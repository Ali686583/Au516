"""Étape 2 : calage temporel scan / odométrie et effet du deskew, mesurés par la netteté à court terme :
scans k et k+4 (0,4 s) projetés avec l'odométrie corrigée, distance médiane au plus proche voisin (points < 1,5 m)."""
import numpy as np
from scipy.spatial import cKDTree
from lib_synth import *

r = load()
t_rel = r['scan_t'] - r['t_act']
od = dict(np.load(OUT + '/odom_corrigee.npz'))
ks = np.where((t_rel > 1) & (t_rel < 239))[0][::3]
# ne garder que les paires en mouvement avec rotation (là où le calage compte)
wv = np.interp(r['scan_t'], od['t'], od['w'])
ks = ks[np.abs(wv[ks]) > 0.15]
print('paires testées :', len(ks))


def crisp(tau, deskew):
    pts = prepare_scans(r, od, tau=tau, deskew=deskew, rmax=1.5)
    P = poses_at(od, r['scan_t'] - tau)
    d = []
    for k in ks:
        a = cm.transform(P[k], pts[k]); b = cm.transform(P[k + 4], pts[k + 4])
        if len(a) < 50 or len(b) < 50:
            continue
        dd, _ = cKDTree(a).query(b)
        d.append(np.median(dd))
    return 1000 * np.median(d)


for deskew in (False, True):
    print('deskew', deskew, ' '.join('tau %.3f : %.2f mm' % (tau, crisp(tau, deskew)) for tau in [0.0, 0.03, 0.05, 0.065, 0.08, 0.10, 0.13]))
