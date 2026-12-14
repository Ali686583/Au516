"""Erreur de cap / position de chaque estimateur aux repassages (vérité = recalage lidar)."""
import numpy as np, math, sys
from common import *

def evaluate(est, A, t):
    """est (N,3) x,y,yaw ; A lignes truth. Renvoie t(k), err cap (deg), err pos (m)."""
    yaw = np.unwrap(est[:, 2])
    k0 = A[:, 0].astype(int); k = A[:, 1].astype(int); n = A[:, 2]
    true_d = -2 * np.pi * n + cm.wrap(A[:, 5])
    eh = np.degrees(yaw[k] - yaw[k0] - true_d)
    ep = []
    for i in range(len(A)):
        rel = cm.between(est[k0[i]], est[k[i]])
        ep.append(math.hypot(rel[0] - A[i, 3], rel[1] - A[i, 4]))
    return t[k], eh, np.array(ep)

if __name__ == '__main__':
    r = load(); t = r['scan_t'] - r['t_act']
    A = np.load('truth.npy')
    ests = {'odometrie': r['odompose'][:, 1:4], 'slam_toolbox': r['slam'][:, 1:4]}
    for f in sys.argv[1:]:
        ests[f] = np.load(f)['P']
    for name, E in ests.items():
        tk, eh, ep = evaluate(E, A, t)
        # pente de dérive en deg/tour (régression sur n)
        n = A[:, 2]
        slope = np.polyfit(n, eh, 1)[0]
        lastlap = n == n.max()
        print('%-22s cap: pente %+6.1f deg/tour, |err| med %5.1f deg, max %5.1f | pos: med %.2f m, p90 %.2f m' % (
            name, slope, np.median(np.abs(eh)), np.abs(eh).max(), np.median(ep), np.percentile(ep, 90)))
        for L in range(1, int(n.max()) + 1):
            m = n == L
            if m.any(): print('      tour +%d : cap %+7.1f deg (std %.1f)  pos %.2f m  (%d paires)' % (L, np.median(eh[m]), np.std(eh[m]), np.median(ep[m]), m.sum()))
