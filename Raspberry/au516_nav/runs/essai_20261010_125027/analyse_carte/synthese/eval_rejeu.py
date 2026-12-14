"""Évalue la sortie de tools/replay_slam.py contre le cap de référence (méthode LiDAR, |err| 0,9° aux repassages).

1) Génère la référence (sur ce PC) :     python eval_rejeu.py --ref         -> cap_reference_5s.csv
2) Après un rejeu (machine ROS / Pi, avec l'accord de l'équipe), coller la ligne imprimée par replay_slam.py :
       python eval_rejeu.py "cap SLAM (deg) : 0s:12 5s:10 ... | fin -17"
   -> dérive de cap du SLAM en °/tour (objectif < 5 ; actuel en direct : +30) et écart max.
Pas de dépendance hors numpy pour l'étape 2."""
import re
import sys
import numpy as np

import os
HERE = os.path.dirname(os.path.abspath(__file__))
LAP_S = 30.5
T_ACT_REL = 20.34  # activation - premier scan (s) ; mouvement de ~20,4 s à ~261 s dans l'horloge du rejeu

if len(sys.argv) > 1 and sys.argv[1] == '--ref':
    sys.path.insert(0, HERE)
    from lib_synth import load, OUT
    r = load()
    rt = r['scan_t'] - r['scan_t'][0]
    yaw = np.degrees(np.unwrap(np.load(OUT + '/poses_lidar.npz')['lidar_slam'][:, 2]))
    g = np.arange(0, rt[-1], 5.0)
    ref = np.interp(g, rt, yaw)
    np.savetxt(HERE + '/cap_reference_5s.csv', np.column_stack((g, ref)), fmt='%.1f', delimiter=',',
               header='t_rejeu_s,cap_reference_deg_deroule (T_act=%.2f s)' % (r['t_act'] - r['scan_t'][0]))
    print('écrit cap_reference_5s.csv ; activation à %.2f s du premier scan' % (r['t_act'] - r['scan_t'][0]))
    sys.exit(0)

line = sys.argv[1]
pairs = re.findall(r'(\d+)s:(-?\d+)', line.split('|')[0])
t = np.array([float(a) for a, _ in pairs])
y = np.degrees(np.unwrap(np.radians([float(b) for _, b in pairs])))
R = np.loadtxt(HERE + '/cap_reference_5s.csv', delimiter=',')
ref = np.interp(t, R[:, 0], R[:, 1])
d = y - ref
d -= d[0]
m = (t >= T_ACT_REL) & (t <= T_ACT_REL + 240)
slope = np.polyfit(t[m], d[m], 1)[0] * LAP_S
print('écart de cap rejeu - référence : fin %+.0f°, max |écart| %.0f° ; dérive %+.1f°/tour (objectif |.| < 5)' % (
    d[m][-1], np.abs(d[m]).max(), slope))
