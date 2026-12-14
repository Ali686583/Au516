"""Étape 6 : fichiers de rejeu pour slam_toolbox (format tools/replay_slam.py : scans, scan_t, odom, amin, inc).
R0 témoin (odométrie enregistrée) ; R1 odométrie corrigée (table d'odométrie + retard 0,17 s) ;
R2 retard 0,17 s seul (ancienne table) ; R3 = R1 + scans redressés (deskew, milieu de balayage) et scan_t - 0,06 s."""
import sys
import numpy as np
from lib_synth import *

sys.path.insert(0, BASE + '/lidar_temps')
from deskew_embarque import deskew_ranges  # numpy seul

r = load()
o = r['odom']


def odom_array(od):
    return np.column_stack((od['t'], od['x'], od['y'], wrap(od['yaw']), od['v'], od['w']))


def save(name, odom, scans=None, scan_t=None):
    np.savez_compressed(OUT + '/' + name, scans=r['scans'] if scans is None else scans,
                        scan_t=r['scan_t'] if scan_t is None else scan_t, odom=odom,
                        amin=r['amin'], inc=r['inc'])
    y = np.unwrap(odom[:, 3])
    print(name, 'cap odométrie total %.1f°' % np.degrees(y[-1] - y[0]))


save('rejeu_R0_temoin.npz', o)
od1 = replay_odom(r, odo_us=ODO_US, odo_rad=ODO_RAD, delay=0.17)
save('rejeu_R1_odom_corrigee.npz', odom_array(od1))
od2 = replay_odom(r, delay=0.17)
save('rejeu_R2_retard_seul.npz', odom_array(od2))
TAU = 0.06
tm = r['scan_t'] - TAU
v = np.interp(tm, od1['t'], od1['v']); w = np.interp(tm, od1['t'], od1['w'])
S = np.empty_like(r['scans'])
for k in range(S.shape[0]):
    S[k], _ = deskew_ranges(r['scans'][k], r['amin'], r['inc'], v[k], w[k], scan_time=0.0999, ref=0.5)
save('rejeu_R3_odom_corrigee_deskew.npz', odom_array(od1), scans=S, scan_t=tm)
