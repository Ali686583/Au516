"""Reconnaissance de lieux par profil de distances (invariant en rotation) -> repassages."""
import numpy as np, math
from common import *

def profiles(r, nb=180):
    S = r['scans'].astype(float)
    S = np.where(np.isfinite(S) & (S > 0.15), S, np.nan)
    a = r['amin'] + r['inc'] * np.arange(S.shape[1]) + math.pi  # angle base_link (au lidar)
    b = (np.floor(((a + math.pi) % (2 * math.pi)) / (2 * math.pi) * nb)).astype(int) % nb
    P = np.full((S.shape[0], nb), np.nan)
    for j in range(nb):
        m = b == j
        with np.errstate(all='ignore'):
            P[:, j] = np.nanmin(S[:, m], axis=1)
    P[P > 4.0] = np.nan
    return P

def best_shift(P, ref):
    """Pour chaque profil (N,nb), distance médiane au profil ref avec décalage circulaire optimal."""
    N, nb = P.shape
    best = np.full(N, np.inf); bs = np.zeros(N, int)
    for s in range(nb):
        R = np.roll(ref, s)
        D = np.abs(np.log(P) - np.log(R)[None, :])  # écart relatif
        cnt = np.sum(np.isfinite(D), 1)
        with np.errstate(all='ignore'):
            md = np.nanmean(np.minimum(D, 0.5), 1)
        md[cnt < nb * 0.35] = np.inf
        upd = md < best
        best[upd] = md[upd]; bs[upd] = s
    return best, bs

if __name__ == '__main__':
    r = load(); t = r['scan_t'] - r['t_act']
    P = profiles(r)
    np.save('profiles.npy', P)
    for tref in [3.0, 10.0, 18.0, 26.0]:
        k0 = int(np.searchsorted(t, tref))
        d, s = best_shift(P, P[k0])
        # minima locaux sous seuil
        cand = [k for k in range(1, len(d) - 1) if d[k] <= d[k - 1] and d[k] <= d[k + 1] and d[k] < 0.12 and abs(t[k] - t[k0]) > 8]
        # regroupe par passage (fenêtre 5 s)
        groups = []
        for k in cand:
            if groups and t[k] - t[groups[-1][-1]] < 5: groups[-1].append(k)
            else: groups.append([k])
        best = [min(g, key=lambda k: d[k]) for g in groups]
        print('ref t=%.1f k=%d' % (tref, k0))
        for k in best:
            print('   t=%6.1f  d=%.3f  shift=%5.1f deg' % (t[k], d[k], s[k] * 2.0))
