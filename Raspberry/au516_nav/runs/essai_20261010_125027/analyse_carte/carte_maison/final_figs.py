"""Figures de synthèse : erreur de cap / position aux repassages vs temps ; carte du tour 1 + localisation."""
import numpy as np, math, json
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
from common import *
from eval_truth import evaluate
r = load(); t = r['scan_t'] - r['t_act']
A = np.load('truth.npy')
E = {'odométrie roues (+48,5°/tour)': r['odompose'][:, 1:4], 'slam_toolbox (+30,0°/tour)': r['slam'][:, 1:4],
     'odométrie, gain lacet x1,153 (+1,2°/tour)': np.load('odom_corr.npz')['P'],
     'maison front-end seul (+0,7°/tour)': np.load('fe_m1.npz')['P'],
     'maison front-end, flou 10 cm (+70°/tour)': np.load('fe_sig010.npz')['P'],
     'maison boucles + graphe (0,0°/tour)': np.load('slam_cov.npz')['P'],
     'maison carte tour 1 + localisation (+0,1°/tour)': np.load('loc_ref.npz')['P']}
fig, ax = plt.subplots(1, 2, figsize=(18, 6.5))
for (name, P), c in zip(E.items(), ['tab:orange', 'tab:red', 'tab:olive', 'tab:cyan', 'tab:gray', 'tab:blue', 'tab:green']):
    tk, eh, ep = evaluate(P, A, t)
    o = np.argsort(tk)
    ax[0].plot(tk[o], eh[o], '.', ms=3, color=c, label=name)
    ax[1].plot(tk[o], 100 * ep[o], '.', ms=3, color=c, label=name)
ax[0].set_ylabel('erreur de cap vs repassage tour 1 (deg)'); ax[0].set_xlabel('t depuis activation (s)'); ax[0].grid(); ax[0].legend(fontsize=8)
ax[0].set_title('Cap : erreur cumulée (vérité = recalage lidar sur les repassages, %d paires)' % len(A))
ax[1].set_ylabel('erreur de position relative (cm)'); ax[1].set_xlabel('t (s)'); ax[1].set_yscale('log'); ax[1].grid(); ax[1].set_title('Position relative au même lieu du tour 1')
plt.tight_layout(); plt.savefig('erreur_cap_repassages.png', dpi=70)

# carte du tour 1 corrigée + trajectoire localisée
d = np.load('carte_tour1.npz'); g = d['grid']; ox, oy = float(d['ox']), float(d['oy'])
L = np.load('loc_ref.npz')['P']
fig, ax = plt.subplots(1, 2, figsize=(18, 7))
img = np.where(g == 100, 0.0, np.where(g == 0, 1.0, 0.75))
for a in ax:
    a.imshow(img, origin='lower', cmap='gray', extent=(ox, ox + g.shape[1] * 0.025, oy, oy + g.shape[0] * 0.025), interpolation='nearest')
    a.set_xlim(-2.0, 2.4); a.set_ylim(-1.8, 1.2)
k1 = np.searchsorted(t, 34.0)
ax[0].plot(L[:k1, 0], L[:k1, 1], 'b-', lw=0.8); ax[0].set_title('(a) carte du tour 1 corrigée à t+34 s (16 boucles, correction 8 cm / 4,8°)')
m = (t >= 34.0) & (t < 240.5)
ax[1].plot(L[m, 0], L[m, 1], 'g-', lw=0.4); ax[1].set_title('(b) tours 2 à 8 localisés sur la carte figée du tour 1')
plt.tight_layout(); plt.savefig('carte_tour1_localisation.png', dpi=70)
