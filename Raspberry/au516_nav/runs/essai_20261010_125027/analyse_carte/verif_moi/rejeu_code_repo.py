"""Rejoue l'essai enregistré à travers le CODE DU DÉPÔT (nav_core/steer_odom.py + logique de
pico_bridge.cmd_cb/integrate), et mesure la dérive de cap contre deux références LiDAR :
 - SLAM LiDAR des agents (poses_lidar.npz, |err| 0,9° aux repassages) ;
 - ma chaîne ICP indépendante (verif_presteer.py) pour le total.
Usage : python rejeu_code_repo.py <racine au516_nav> <dossier essai> <poses_lidar.npz>"""
import json, math, sys
import numpy as np

root, run, ref_path = sys.argv[1:4]
sys.path.insert(0, root)
from au516_nav.nav_core.steer_odom import SteerOdom, interp
from au516_nav.nav_core.control import twist_to_ackermann, clamp

# paramètres de pico_bridge.yaml, lus dans le fichier pour ne rien recopier à la main
import re
y = open(root + '/config/pico_bridge.yaml', encoding='utf-8').read()
def lst(k):
    return [float(v) for v in re.search(r'\n\s*%s:\s*\[([^\]]*)\]' % k, y).group(1).split(',')]
def val(k):
    return float(re.search(r'\n\s*%s:\s*([-\d.]+)' % k, y).group(1))
cal_us, cal_rad = lst('steer_cal_us'), lst('steer_cal_rad')
pairs = sorted(zip(cal_rad, cal_us)); CAL = ([p[0] for p in pairs], [p[1] for p in pairs])

class Veh:  # comme PicoBridge pour twist_to_ackermann (pas de max_steer_right)
    wheelbase = val('wheelbase'); max_steer = val('max_steer')
L = Veh.wheelbase
def pulse_of(delta):
    return int(round(clamp(interp(delta, CAL[0], CAL[1]), 1000, 2000)))

d = np.load(run + '/fusion.npz')
cmd, wheel, st = d['cmd'], d['wheel'], d['scan_t']
ev = [json.loads(l) for l in open(run + '/events.jsonl', encoding='utf-8') if l.strip()]
dbg = [json.loads(l) for l in open(run + '/nav_debug.jsonl', encoding='utf-8') if l.strip()]
t_on, t_off = dbg[0]['t'], dbg[-1]['t']

def replay(odom_us, odom_rad, delay):
    so = SteerOdom(pulse_of, odom_us, odom_rad, delay)
    ev = sorted([(t, 0, v, w) for t, v, w in cmd] + [(t, 1, vl, vr) for t, vl, vr in wheel])
    delta_cmd, yaw, prev = 0.0, 0.0, None
    T, Y = [], []
    for t, kind, a, b in ev:
        if kind == 0:
            v, dl = twist_to_ackermann(a, b, Veh, delta_cmd)
            delta_cmd = clamp(dl, CAL[0][0], CAL[0][-1])
            so.command(t, delta_cmd)
        else:
            if prev is not None:
                dt = t - prev
                yaw += 0.5 * (a + b) * math.tan(so.delta(t, delta_cmd)) / L * dt
            prev = t
            T.append(t); Y.append(yaw)
    return np.array(T), np.array(Y)

ref = np.load(ref_path)['lidar_slam'][:, 2]
ref = np.unwrap(ref)
m = (st >= t_on) & (st <= t_off)
LAP = 30.5
def score(T, Y, name):
    y = np.interp(st[m], T, Y)
    e = np.degrees((y - y[0]) - (ref[m] - ref[m][0]))
    tt = st[m] - st[m][0]
    slope = np.polyfit(tt, e, 1)[0] * LAP
    h = tt < 120
    s1 = np.polyfit(tt[h], e[h], 1)[0] * LAP; s2 = np.polyfit(tt[~h], e[~h], 1)[0] * LAP
    tot = (y[-1] - y[0]) / 2 / math.pi
    print(f'{name:38s} total {tot:+.3f} tours | dérive {slope:+6.1f} °/tour (moitiés {s1:+.1f} / {s2:+.1f}) '
          f'| |err| max {np.abs(e).max():5.1f}°')

print(f'référence LiDAR : total {(ref[m][-1]-ref[m][0])/2/math.pi:+.3f} tours')
score(*replay(None, None, 0.0), 'odométrie actuelle (rejeu)')
score(*replay(lst('odom_steer_cal_us'), lst('odom_steer_cal_rad'), 0.0), 'table seule')
score(*replay(None, None, val('steer_delay')), 'retard seul %.2f s' % val('steer_delay'))
for dl in (0.15, val('steer_delay'), 0.19):
    score(*replay(lst('odom_steer_cal_us'), lst('odom_steer_cal_rad'), dl), 'table + retard %.2f s' % dl)
