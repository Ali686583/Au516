"""Gain réel du cap odométrique (braquage commandé) : comparaison au cap lidar (SLAM maison) par fenêtres de 1 s."""
import numpy as np, math
from common import *
r = load(); t = r['scan_t'] - r['t_act']
P = np.load('slam_cov.npz')['P']
yl = np.unwrap(P[:, 2]); yo = np.unwrap(r['odompose'][:, 3])
act = (t > 0) & (t < 240)
idx = np.where(act)[0][::10]  # fenêtres de ~1 s
dl = np.diff(yl[idx]); do = np.diff(yo[idx])
od = r['odom']; tod = od[:, 0] - r['t_act']
v = np.array([np.mean(od[(tod >= t[a]) & (tod < t[b]), 4]) for a, b in zip(idx[:-1], idx[1:])])
print('total : lidar %.3f tours, odométrie %.3f tours, rapport %.4f' % (dl.sum() / 2 / np.pi, do.sum() / 2 / np.pi, dl.sum() / do.sum()))
for name, m in [('avant, virage droite (odo<0)', (v > 0.05) & (do < -0.05)), ('avant, virage gauche (odo>0)', (v > 0.05) & (do > 0.05)),
                ('avant, quasi droit', (v > 0.05) & (np.abs(do) <= 0.05)), ('arrière', v < -0.05)]:
    if m.sum() < 3: print(name, 'n=', m.sum()); continue
    g = np.sum(dl[m] * do[m]) / np.sum(do[m] ** 2)
    print('%-30s n=%3d  somme lidar %+.2f rad, odo %+.2f rad, gain moindres carrés %.3f, rapport des sommes %.3f, biais moyen %+.2f deg/s' % (
        name, m.sum(), dl[m].sum(), do[m].sum(), g, dl[m].sum() / do[m].sum(), np.degrees(np.mean(dl[m] - do[m])) ))
# bijection braquage : regression w_lidar*L/v vs tan(delta_cmd)
cmd = r['cmd']
