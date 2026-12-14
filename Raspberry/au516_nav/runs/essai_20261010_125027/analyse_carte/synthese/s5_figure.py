"""Étape 5 : figure avant / après (avant_apres.png)."""
import json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from lib_synth import *

r = load()
t = r['scan_t'] - r['t_act']
G = np.load(OUT + '/grilles.npz')
J1 = json.load(open(OUT + '/s1_odom.json'))
J3 = json.load(open(OUT + '/s3_lidar.json'))
J4 = json.load(open(OUT + '/s4_cartes.json'))
D = np.load(OUT + '/poses_lidar.npz')
TXT, TXT2, GRID = '#191919', '#666666', '#d9d9d9'
SER = ['#257de0', '#f47230', '#00b894', '#6a4ce2']  # bleu, orange, aqua, violet (ordre fixe)


def show(ax, g, ox, oy, res, title, sub):
    img = np.full(g.shape + (3,), 0.86)
    img[g == 0] = 1.0
    img[g == 100] = 0.10
    h, w = g.shape
    ax.imshow(img, origin='lower', extent=[ox, ox + w * res, oy, oy + h * res], interpolation='nearest')
    iy, ix = np.nonzero(g == 100)
    cx, cy = ox + np.median(ix) * res, oy + np.median(iy) * res
    H = 2.4
    ax.set_xlim(cx - H, cx + H); ax.set_ylim(cy - H, cy + H)
    ax.set_aspect('equal')
    ax.set_title(title, fontsize=11, color=TXT, loc='left', fontweight='bold')
    ax.text(0.0, -0.015, sub, transform=ax.transAxes, va='top', ha='left', fontsize=8.5, color=TXT2)
    ax.set_xticks([]); ax.set_yticks([])
    for s in ax.spines.values():
        s.set_color(GRID)
    # échelle 1 m
    ax.plot([cx - H + 0.2, cx - H + 1.2], [cy - H + 0.2] * 2, color=TXT, lw=2)
    ax.text(cx - H + 0.7, cy - H + 0.28, '1 m', ha='center', fontsize=7.5, color=TXT)


fig = plt.figure(figsize=(17, 11.5), dpi=110)
gsp = fig.add_gridspec(2, 3, hspace=0.34, wspace=0.18)
M = np.load(r['maps'][-1])
st = J4['slam_toolbox']; oc = J4['odom_corrigee']; ls = J4['lidar_slam']; oa = J4['odom_actuelle']
e = {k: J1[k] for k in ['odom_enregistree', 'slam_toolbox', 'table+retard_0.17@tau0.075']}
ax = fig.add_subplot(gsp[0, 0])
show(ax, M['grid'], float(M['ox']), float(M['oy']), float(M['res']), 'AVANT : carte slam_toolbox finale (/map réelle)',
     'cap : +%.1f°/tour de dérive | axe du rectangle : %.0f° de rotation sur 8 tours\n'
     'tours 2..8 superposés au tour 1 (< 5 cm) : %.0f %% des points' % (
         e['slam_toolbox']['pente'], st['axe_ecart_max_deg'], 100 * st['coherence_moy']))
ax = fig.add_subplot(gsp[0, 1])
show(ax, G['odom_corrigee_g'], *G['odom_corrigee_o'], 0.025, 'Odométrie corrigée seule (scans projetés)',
     'table d\'odométrie + retard 0,17 s + calage 0,06 s + deskew\n'
     'cap : %+.1f°/tour | axe : %.1f° sur 8 tours | superposition : %.0f %%\n(le cap est juste, la position dérive encore)' % (
         e['table+retard_0.17@tau0.075']['pente'], oc['axe_ecart_max_deg'], 100 * oc['coherence_moy']))
ax = fig.add_subplot(gsp[0, 2])
show(ax, G['lidar_slam_g'], *G['lidar_slam_o'], 0.025, 'APRÈS : méthode LiDAR (SLAM numpy + boucles)',
     'amorcée par l\'odométrie corrigée, mêmes scans redressés\n'
     'cap : %+.1f°/tour | axe : %.1f° sur 8 tours | superposition : %.0f %%' % (
         J3['lidar_slam']['pente'], ls['axe_ecart_max_deg'], 100 * ls['coherence_moy']))
ax = fig.add_subplot(gsp[1, 0])
show(ax, G['odom_actuelle_g'], *G['odom_actuelle_o'], 0.025, 'Référence : odométrie actuelle (scans projetés)',
     'cap : %+.1f°/tour | axe : %.0f° sur 8 tours | superposition : %.0f %%' % (
         e['odom_enregistree']['pente'], oa['axe_ecart_max_deg'], 100 * oa['coherence_moy']))

# erreur de cap par tour (médiane aux repassages, vérité indépendante truth_fine)
ax = fig.add_subplot(gsp[1, 1])
ests = [('odométrie actuelle', r['odompose'][:, 1:4]), ('slam_toolbox', r['slam'][:, 1:4]),
        ('odométrie corrigée', D['odo_c']), ('méthode LiDAR', D['lidar_slam'])]
for i, (nm, E) in enumerate(ests):
    ev = evaluate(E)
    L = sorted(ev['par_tour'])
    y = [ev['par_tour'][l][0] for l in L]
    ax.plot(L, y, color=SER[i], lw=2, marker='o', ms=6, mec='white', mew=1.5, zorder=3)
    yl = {'odométrie corrigée': 22, 'méthode LiDAR': -22}.get(nm, y[-1])
    ax.annotate('%s (%+.1f°/tour)' % (nm, ev['pente']), (L[-1], y[-1]), (L[-1] + 0.25, yl), color=TXT, fontsize=8.5,
                va='center', arrowprops=dict(arrowstyle='-', color=TXT2, lw=0.6) if yl != y[-1] else None)
ax.axhline(0, color=TXT2, lw=0.8)
ax.set_xlim(0.7, 10.4)
ax.set_xlabel('tours écoulés depuis le passage de référence (tour 1)', fontsize=9, color=TXT2)
ax.set_ylabel('erreur de cap (°), médiane aux repassages', fontsize=9, color=TXT2)
ax.set_title('Dérive de cap mesurée aux repassages', fontsize=11, color=TXT, loc='left', fontweight='bold')
ax.grid(axis='y', color=GRID, lw=0.6)
ax.tick_params(labelsize=8, colors=TXT2)
for s in ['top', 'right']:
    ax.spines[s].set_visible(False)
ax.text(0.0, -0.17, 'Vérité : 292 recalages ICP scan contre scan aux repassages (sans odométrie ni SLAM).',
        transform=ax.transAxes, fontsize=8, color=TXT2)

# tableau des métriques
ax = fig.add_subplot(gsp[1, 2]); ax.axis('off')
ep = J3['epreuve_carte_tour1_localisation']
rows = [('', 'dérive\n°/tour', '|err cap|\nméd.', 'err pos.\nméd.', 'tours\nsuperp.', 'cases\noccupées'),
        ('odométrie actuelle', '%+.1f' % e['odom_enregistree']['pente'], '%.0f°' % e['odom_enregistree']['cap_med'],
         '%.0f cm' % (100 * e['odom_enregistree']['pos_med']), '%.0f %%' % (100 * oa['coherence_moy']), '%d' % oa['cases_occupees']),
        ('slam_toolbox', '%+.1f' % e['slam_toolbox']['pente'], '%.0f°' % e['slam_toolbox']['cap_med'],
         '%.0f cm' % (100 * e['slam_toolbox']['pos_med']), '%.0f %%' % (100 * st['coherence_moy']), '%d' % st['cases_occupees']),
        ('odométrie corrigée', '%+.1f' % e['table+retard_0.17@tau0.075']['pente'], '%.1f°' % e['table+retard_0.17@tau0.075']['cap_med'],
         '%.0f cm' % (100 * e['table+retard_0.17@tau0.075']['pos_med']), '%.0f %%' % (100 * oc['coherence_moy']), '%d' % oc['cases_occupees']),
        ('méthode LiDAR', '%+.1f' % J3['lidar_slam']['pente'], '%.1f°' % J3['lidar_slam']['cap_med'],
         '%.0f cm' % (100 * J3['lidar_slam']['pos_med']), '%.0f %%' % (100 * ls['coherence_moy']), '%d' % ls['cases_occupees']),
        ('carte tour 1 + loc.', '%+.1f' % ep['pente'], '%.1f°' % ep['cap_med'], '%.0f cm' % (100 * ep['pos_med']), '-', '-')]
tb = ax.table(cellText=rows, loc='upper left', cellLoc='center', colWidths=[0.30, 0.13, 0.13, 0.14, 0.13, 0.14])
tb.auto_set_font_size(False); tb.set_fontsize(8); tb.scale(1, 2.3)
for (i, j), c in tb.get_celld().items():
    c.set_edgecolor(GRID); c.set_text_props(color=TXT)
    if i == 0:
        c.set_text_props(color=TXT2)
    if j == 0:
        c.set_text_props(ha='left')
ax.set_title('Métriques (même règle d\'occupation pour toutes les cartes reconstruites)', fontsize=10, color=TXT, loc='left',
             fontweight='bold')
ax.text(0.04, 0.02, 'Coût PC : méthode LiDAR %.1f ms/scan (méd.), localisation tour 2 %.1f ms/scan (méd.), p95 %.1f ms.\n'
        'Pi 5 estimé x8,5 (non mesuré). « tours superposés » = part des points des tours 2-8\n'
        'à moins de 5 cm du nuage du tour 1. Cases occupées : carte reconstruite, rayons <= 3 m.' % (
            J3['lidar_slam']['ms_med'], ep['ms_med'], ep['ms_p95']), transform=ax.transAxes, fontsize=8, color=TXT2)
fig.suptitle('Essai 2026-10-10 12:50 : 7,7 tours en sens horaire. Avant / après corrections (analyse hors ligne)',
             fontsize=13, color=TXT, x=0.01, ha='left')
fig.savefig(OUT + '/avant_apres.png', bbox_inches='tight', facecolor='white')
print('ok')
