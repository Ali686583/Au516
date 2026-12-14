"""Synthèse : bibliothèque commune (hors ligne). Les fonctions marquées EMBARQUABLE n'utilisent que numpy/math.

- replay_odom   : rejoue pico_bridge.integrate() sur les commandes réellement reçues (table de braquage
                  d'odométrie + retard du braquage) -> odométrie corrigée (EMBARQUABLE : même calcul que
                  le code proposé pour pico_bridge, ici vectorisé).
- deskew_pts    : compensation du mouvement pendant le balayage (sens vérifié : indice 719 acquis en premier,
                  indice 0 en dernier), référence = milieu du balayage (EMBARQUABLE).
- evaluate      : erreur de cap / position aux repassages (vérité indépendante truth_fine.npy du vérificateur
                  carte_maison : ICP point-à-ligne scan contre scan, sans odométrie ni SLAM).
"""
import math
import os
import sys

import numpy as np

PKG = 'C:/Users/rmati/OneDrive/Cours 2026/Navigation autonome - Projet cursus/Gitoube/Au516/Raspberry/au516_nav'
RUN = PKG + '/runs/essai_20261010_125027'
BASE = 'C:/Users/rmati/AppData/Local/Temp/claude/s/269303975443/scratchpad/carte'
OUT = BASE + '/synthese'
sys.path.insert(0, PKG)
sys.path.insert(0, BASE + '/carte_maison')

from au516_nav.runlog import load_run  # noqa: E402
import carte_maison as cm  # noqa: E402  (numpy seul)

L_WB = 0.172
CAL_US_OLD = [1000.0, 1451.0, 1500.0, 2000.0]
CAL_RAD_OLD = [0.3246, 0.0, -0.0297, -0.2548]
# table d'ODOMÉTRIE proposée (braquage effectif par mètre encodeur, mesuré au LiDAR, enquête odométrie)
ODO_US = [1000.0, 1226.0, 1451.0, 1717.0, 2000.0]
ODO_RAD = [0.3371, 0.2127, 0.0084, -0.1373, -0.2754]

_cache = {}


def load():
    if 'r' not in _cache:
        r = load_run(RUN)
        r['t_act'] = [e['t'] for e in r['events'] if e['type'] == 'activation'][0]
        _cache['r'] = r
    return _cache['r']


def wrap(a):
    return (np.asarray(a) + np.pi) % (2 * np.pi) - np.pi


# ----------------------------------------------------------------------------- commandes -> impulsions
def pulses_from_cmd(r):
    """Reproduit pico_bridge.cmd_cb + send_command : (t, delta_cmd, impulsion) à chaque /cmd_vel."""
    cal = sorted(zip(CAL_RAD_OLD, CAL_US_OLD))
    xs, ys = [c[0] for c in cal], [c[1] for c in cal]
    right, left = 0.2548, 0.3246  # max_steer (nav.yaml/pico_bridge), clamp sur la table
    last = 0.0
    out = []
    for t, v, w in r['cmd']:
        if abs(v) >= 1e-3:
            d = math.atan(L_WB * w / v)
            d = max(-right, min(left, d))
            d = max(xs[0], min(xs[-1], d))
            last = d
        out.append((t, last, round(float(np.interp(last, xs, ys)))))
    return np.array(out)


def table(us, rad):
    o = np.argsort(us)
    return np.asarray(us, float)[o], np.asarray(rad, float)[o]


def replay_odom(r, odo_us=None, odo_rad=None, delay=0.0, gain=1.0, src=None):
    """Odométrie pico_bridge rejouée aux instants de /odom.
    v = vitesse encodeurs publiée ; δ utilisé = table(impulsion envoyée il y a `delay` s).
    odo_us/odo_rad None -> ancienne table (= odométrie actuelle si delay=0, gain=1).
    Renvoie dict t, x, y, yaw (non replié), v, w."""
    o = r['odom']
    to, v = o[:, 0], o[:, 4]
    dt = np.r_[0.02, np.diff(to)]
    P = pulses_from_cmd(r) if src is None else src
    tc, pc = P[:, 0], P[:, 2]
    if odo_us is None:
        us, rad = table(CAL_US_OLD, CAL_RAD_OLD)
    else:
        us, rad = table(odo_us, odo_rad)
    j = np.searchsorted(tc, to - delay, side='right') - 1
    pulse = np.where(j >= 0, pc[np.clip(j, 0, None)], 1451.0)
    d = np.interp(pulse, us, rad)
    w = gain * v * np.tan(d) / L_WB
    yaw = np.cumsum(w * dt)
    ym = yaw - w * dt / 2
    x = np.cumsum(v * np.cos(ym) * dt)
    y = np.cumsum(v * np.sin(ym) * dt)
    # même origine que l'odométrie enregistrée
    x0, y0, th0 = o[0, 1], o[0, 2], o[0, 3]
    c, s = math.cos(th0), math.sin(th0)
    X = x0 + c * x - s * y
    Y = y0 + s * x + c * y
    return dict(t=to, x=X, y=Y, yaw=yaw + th0, v=v, w=w, pulse=pulse, delta=d)


def poses_at(od, t):
    """Pose odométrique interpolée aux instants t (cap déroulé)."""
    return np.column_stack((np.interp(t, od['t'], od['x']), np.interp(t, od['t'], od['y']),
                            np.interp(t, od['t'], od['yaw'])))


# ----------------------------------------------------------------------------- scans
def deskew_pts(pts, idx, n, v, w, period=0.1, ref=0.5):
    """EMBARQUABLE. Points base_link acquis pendant le balayage -> base_link à l'instant de référence.
    Indice n-1 acquis en premier, indice 0 en dernier (vérifié : verif_lidar_temps, verif_environnement)."""
    if pts.shape[0] == 0:
        return pts
    dt = ((n - 1 - idx) / n - ref) * period
    th = w * dt
    ds = v * dt
    tx, ty = ds * np.cos(0.5 * th), ds * np.sin(0.5 * th)
    c, s = np.cos(th), np.sin(th)
    return np.column_stack((c * pts[:, 0] - s * pts[:, 1] + tx, s * pts[:, 0] + c * pts[:, 1] + ty))


def prepare_scans(r, od=None, tau=0.0, deskew=True, rmin=0.15, rmax=5.0):
    """Points base_link de chaque scan (filtre carrosserie rmin=0,15 m + boîte du châssis, portée max rmax),
    redressés avec v encodeurs et w de l'odométrie `od` à l'instant milieu de balayage t_recv - tau."""
    S = r['scans']
    n = S.shape[1]
    tm = r['scan_t'] - tau
    if od is not None:
        v = np.interp(tm, od['t'], od['v'])
        w = np.interp(tm, od['t'], od['w'])
    out = []
    for k in range(S.shape[0]):
        p, idx = cm.scan_to_base(S[k], r['amin'], r['inc'], rmin=rmin, rmax=rmax)
        if deskew and od is not None:
            p = deskew_pts(p, idx, n, v[k], w[k])
        out.append(p)
    return out


# ----------------------------------------------------------------------------- vérité / évaluation
TRUTH = np.load(BASE + '/verif_carte_maison/truth_fine.npy')  # k0, k, n, x, y, yaw_rel, ...


def evaluate(est, R=TRUTH):
    """est (N,3) poses aux scans. Renvoie dict : pente (°/tour), |err| cap med/p95, pos med/p90, par tour."""
    yaw = np.unwrap(est[:, 2])
    k0, k, n = R[:, 0].astype(int), R[:, 1].astype(int), R[:, 2]
    eh = np.degrees(yaw[k] - yaw[k0] - (-2 * np.pi * n + R[:, 5]))
    ep = np.array([math.hypot(*(cm.between(est[a], est[b])[:2] - R[i, 3:5])) for i, (a, b) in enumerate(zip(k0, k))])
    per = {int(L): (float(np.median(eh[n == L])), float(np.median(ep[n == L]))) for L in np.unique(n)}
    return dict(pente=float(np.polyfit(n, eh, 1)[0]), cap_med=float(np.median(np.abs(eh))),
                cap_p95=float(np.percentile(np.abs(eh), 95)), pos_med=float(np.median(ep)),
                pos_p90=float(np.percentile(ep, 90)), tour1_pos=per.get(1, (0, 0))[1], tour1_cap=per.get(1, (0, 0))[0],
                par_tour=per, eh=eh, ep=ep, n=n, tk=R[:, 1].astype(int))


def fmt(e):
    return 'pente %+6.1f°/tour | |err cap| med %5.1f° p95 %5.1f° | pos med %5.1f cm p90 %5.1f cm | tour+1 : cap %+5.1f°, pos %4.1f cm' % (
        e['pente'], e['cap_med'], e['cap_p95'], 100 * e['pos_med'], 100 * e['pos_p90'], e['tour1_cap'], 100 * e['tour1_pos'])
