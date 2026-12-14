#!/usr/bin/env python3
"""Rejeu hors ligne d'un essai réel : quelle règle du navigateur a arrêté la voiture ?

    python tools/replay_rec.py data/essais/rec_essai4.npz [--set cle=valeur ...] [--from T] [--to T]
                               [--plot sortie.png] [--no-map]

Le fichier .npz vient de tools/record_run.py (odom, wheel, cmd, slam, scans, scan_t, amin, inc).
On redonne au navigateur ACTUEL (nav_core/navigator.py + config/nav.yaml) ce que le nœud
`local_navigator` lui donnait pendant l'essai, scan après scan (cf. scan_cb) :
  - points = scan_to_points(ranges, amin, inc, lidar_min_range, 8.0, véhicule) ;
  - dt     = temps écoulé depuis le scan précédent ;
  - pose   = map -> base_link (pose SLAM enregistrée, interpolée à l'heure du scan) ;
  - carte  = approximation de /map reconstruite avec twin.MapEmulator à partir des scans et des
             poses SLAM enregistrés (un scan intégré tous les 0,2 m / 0,15 rad, carte republiée
             chaque seconde). --no-map : aucune carte (comme use_map:=false).
Le navigateur (neuf, mémoire d'impasses vide) démarre 0,3 s avant la première commande /cmd_vel non
nulle et s'arrête avec le dernier /cmd_vel (fin de la navigation réelle), sauf --from / --to.

ATTENTION, rejeu en BOUCLE OUVERTE : le navigateur rejoué voit les vrais scans mais ses commandes
ne sont pas appliquées. Son état interne (minuteries, essais de manœuvre, cap intégré) peut donc
s'écarter de celui du vrai navigateur. L'outil le mesure : à chaque scan, la commande rejouée
(signe de v, côté du braquage) est comparée à la commande /cmd_vel enregistrée la plus proche, et
la première divergence de plus de 0,5 s est signalée. Après elle, le diagnostic n'est qu'indicatif.

Les temps affichés sont en secondes depuis le début de l'enregistrement (t) et depuis le départ
du rejeu (t+). Les messages sont en ASCII (console Windows).
"""

import argparse
import copy
import math
import sys
from dataclasses import fields
from pathlib import Path
from types import SimpleNamespace

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from au516_nav.nav_core import twin  # noqa: E402
from au516_nav.nav_core.geometry import analyse_strips, arc_free, scan_to_points  # noqa: E402
from au516_nav.nav_core.mapping import DeadEndMemory  # noqa: E402
from au516_nav.nav_core import navigator as _navigator  # noqa: E402
from au516_nav.nav_core.navigator import (  # noqa: E402
    DRIVE,
    STOPPED,
    STOPPING,
    TURN_FORWARD,
    TURN_REVERSE,
    LocalNavigator,
)

# Détails internes du navigateur, utilisés seulement pour EXPLIQUER les transitions
_corner_blocked = getattr(_navigator, '_corner_blocked', None)
VISITED_CELL = getattr(_navigator, 'VISITED_CELL', 0.025)

RANGE_MAX = 8.0  # m : portée gardée pour le navigateur
SLAM_MIN_RANGE = 0.12  # m : min_laser_range de config/slam_toolbox.yaml (carrosserie ignorée)
START_LEAD = 0.3  # s avant la première commande non nulle
CMD_MAX_GAP = 0.25  # s : au-delà, pas de commande réelle « à cet instant »
DIVERGE_MIN = 0.5  # s de désaccord continu pour parler de divergence
STEER_DEAD = math.radians(3.0)  # zone morte pour comparer le côté du braquage
STEER_TOL = math.radians(6.0)  # deux braquages plus proches que ça sont « du même côté »
WEDGE_DIST = 0.02  # m : seuil « coincé » codé en dur dans navigator._turnaround
SNAP = (
    'state', 'timer', 'turn_yaw', 'turn_side', 'cycles', 'stall', 'moved', 'last_kappa',
    'phase_dist', 'rev_dist', 'rev_delta', 'straight_rev', 'straight_tried', 'theta',
)


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def _deg(a):
    return math.degrees(a)


# ---------------------------------------------------------------------------- enregistrement
class Recording:
    """Essai enregistré par record_run.py ; les temps sont ramenés à 0 au premier scan."""

    def __init__(self, path):
        d = np.load(path)
        order = np.argsort(d['scan_t'], kind='stable')  # scans dans l'ordre du temps
        self.t_abs0 = float(d['scan_t'][order[0]])
        self.scan_t = d['scan_t'][order] - self.t_abs0
        self.scans = d['scans'][order]
        self.amin, self.inc = float(d['amin']), float(d['inc'])
        cmd = self._table(d, 'cmd', 3)
        slam = self._table(d, 'slam', 4)
        odom = self._table(d, 'odom', 6)
        wheel = self._table(d, 'wheel', 3)
        self.cmd_t, self.cmd_v, self.cmd_w = cmd[:, 0], cmd[:, 1], cmd[:, 2]
        self.slam_t, self.slam_x, self.slam_y = slam[:, 0], slam[:, 1], slam[:, 2]
        self.slam_yaw = np.unwrap(slam[:, 3]) if slam.shape[0] else slam[:, 3]
        self.odom_t = odom[:, 0]
        self.odom_yaw = np.unwrap(odom[:, 3]) if odom.shape[0] else odom[:, 3]
        self.wheel_t = wheel[:, 0]
        self.wheel_v = 0.5 * (wheel[:, 1] + wheel[:, 2])

    def _table(self, d, key, ncol):
        if key not in d.files:
            return np.zeros((0, ncol))
        a = np.array(d[key], dtype=float).reshape(-1, ncol)
        a = a[np.argsort(a[:, 0], kind='stable')]
        a[:, 0] -= self.t_abs0
        return a

    def slam_pose(self, t, timeout=1.0):
        """Pose map -> base_link à l'instant t ; None avant la première (ou si elle est trop vieille)."""
        if self.slam_t.size == 0 or t < self.slam_t[0] - 1e-3 or t > self.slam_t[-1] + timeout:
            return None
        return (
            float(np.interp(t, self.slam_t, self.slam_x)),
            float(np.interp(t, self.slam_t, self.slam_y)),
            _wrap(float(np.interp(t, self.slam_t, self.slam_yaw))),
        )

    def slam_yaw_at(self, t):
        """Cap SLAM déroulé (rad) à l'instant t, NaN s'il n'y a pas de pose."""
        if self.slam_t.size == 0:
            return float('nan')
        return float(np.interp(t, self.slam_t, self.slam_yaw))

    def slam_xy_at(self, t):
        if self.slam_t.size == 0:
            return float('nan'), float('nan')
        return float(np.interp(t, self.slam_t, self.slam_x)), float(np.interp(t, self.slam_t, self.slam_y))

    def odom_yaw_at(self, t):
        if self.odom_t.size == 0:
            return float('nan')
        return float(np.interp(t, self.odom_t, self.odom_yaw))

    def wheel_dist(self, t0, t1):
        """Distance signée parcourue par les roues arrière entre t0 et t1 (codeurs)."""
        m = (self.wheel_t >= t0) & (self.wheel_t <= t1)
        if m.sum() < 2:
            return float('nan')
        t, v = self.wheel_t[m], self.wheel_v[m]
        return float(np.sum(0.5 * (v[1:] + v[:-1]) * np.diff(t)))

    def cmd_near(self, t):
        """Commande /cmd_vel la plus proche de t : (v, omega), ou None s'il n'y en a pas à moins
        de CMD_MAX_GAP (navigation réelle en pause)."""
        if self.cmd_t.size == 0:
            return None
        k = int(np.searchsorted(self.cmd_t, t))
        best = min((j for j in (k - 1, k) if 0 <= j < self.cmd_t.size), key=lambda j: abs(self.cmd_t[j] - t))
        if abs(self.cmd_t[best] - t) > CMD_MAX_GAP:
            return None
        return float(self.cmd_v[best]), float(self.cmd_w[best])


# ---------------------------------------------------------------------------- réglages
def _typed(cur, text):
    """Convertit `text` dans le type de la valeur actuelle `cur`."""
    if isinstance(cur, bool):
        low = text.strip().lower()
        if low in ('1', 'true', 'vrai', 'oui', 'yes', 'on'):
            return True
        if low in ('0', 'false', 'faux', 'non', 'no', 'off'):
            return False
        raise ValueError('booleen attendu (true/false)')
    if isinstance(cur, int):
        return int(text)
    if isinstance(cur, float):
        return float(text)
    if isinstance(cur, tuple):
        return tuple(float(x) for x in text.replace('[', '').replace(']', '').split(','))
    return type(cur)(text)


def apply_overrides(veh, params, items):
    """--set cle=valeur : champ de NavParams ou de VehicleParams (préfixes nav. / vehicle. admis)."""
    done = []
    for item in items:
        key, sep, val = item.partition('=')
        key = key.strip()
        if not sep or not key:
            raise SystemExit('--set attend cle=valeur (recu : %r)' % item)
        targets = [params, veh]
        if key.startswith('nav.'):
            key, targets = key[4:], [params]
        elif key.startswith('vehicle.'):
            key, targets = key[8:], [veh]
        obj = next((o for o in targets if key in {f.name for f in fields(o)}), None)
        if obj is None:
            names = sorted(f.name for o in (params, veh) for f in fields(o))
            raise SystemExit('--set : champ inconnu %r. Champs : %s' % (key, ', '.join(names)))
        old = getattr(obj, key)
        try:
            new = _typed(old, val)
        except ValueError as e:
            raise SystemExit('--set %s : valeur %r invalide (%s)' % (key, val, e))
        setattr(obj, key, new)
        done.append((type(obj).__name__, key, old, new))
    return done


# ---------------------------------------------------------------------------- géométrie
def laser_pose(pose, veh):
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return (x + c * veh.laser_x - s * veh.laser_y, y + s * veh.laser_x + c * veh.laser_y, yaw + veh.laser_yaw)


def ranges_for_map(ranges, amin, inc, veh):
    """Distances utilisées pour la carte : sans les retours de la carrosserie ni ceux que
    slam_toolbox ignore (r < min_laser_range)."""
    r = np.asarray(ranges, dtype=float)
    a = amin + inc * np.arange(r.size) + veh.laser_yaw
    fin = np.isfinite(r)
    rr = np.where(fin, r, 0.0)
    x, y = rr * np.cos(a) + veh.laser_x, rr * np.sin(a) + veh.laser_y
    body = (x > -veh.rear_overhang) & (x < veh.front_overhang) & (np.abs(y) < veh.width / 2)
    return np.where(fin & ~body & (r >= SLAM_MIN_RANGE), r, np.inf)


def world_points(rec, i, pose, veh, r_cap):
    """Points du scan i (hors carrosserie, r <= r_cap) dans le repère de la carte."""
    r = ranges_for_map(rec.scans[i], rec.amin, rec.inc, veh)
    ok = np.isfinite(r) & (r <= r_cap)
    lx, ly, lyaw = laser_pose(pose, veh)
    a = lyaw + rec.amin + rec.inc * np.nonzero(ok)[0]
    return lx + r[ok] * np.cos(a), ly + r[ok] * np.sin(a)


def map_bounds(rec, veh, r_cap=6.0):
    """Emprise (x0, y0, x1, y1) de la carte : poses SLAM et impacts jusqu'à r_cap."""
    lo, hi = np.array([np.inf, np.inf]), np.array([-np.inf, -np.inf])
    for i in range(0, rec.scan_t.size, 4):
        pose = rec.slam_pose(rec.scan_t[i])
        if pose is None:
            continue
        px, py = world_points(rec, i, pose, veh, r_cap)
        px, py = np.append(px, pose[0]), np.append(py, pose[1])
        lo = np.minimum(lo, (px.min(), py.min()))
        hi = np.maximum(hi, (px.max(), py.max()))
    if not np.all(np.isfinite(lo)):
        return (-1.0, -1.0, 1.0, 1.0)
    return (float(lo[0]), float(lo[1]), float(hi[0]), float(hi[1]))


def nearest_to_body(points, veh):
    """Obstacle le plus proche de la carrosserie : (distance m, côté)."""
    if points.shape[0] == 0:
        return float('inf'), 'rien en vue'
    x, y = points[:, 0], points[:, 1]
    hw = veh.width / 2
    ex = np.maximum(np.maximum(-veh.rear_overhang - x, x - veh.front_overhang), 0.0)
    ey = np.maximum(np.abs(y) - hw, 0.0)
    d = np.hypot(ex, ey)
    k = int(d.argmin())
    where = 'avant' if x[k] > veh.front_overhang else 'arriere' if x[k] < -veh.rear_overhang else 'flanc'
    where += ' gauche' if y[k] > hw else ' droit' if y[k] < -hw else ''
    return float(d[k]), where


# ---------------------------------------------------------------------------- commandes
def cmd_class(v, omega, veh):
    """(signe de v, angle de braquage ou None à l'arrêt). Le Pico garde le braquage si |v| < 1e-3."""
    if abs(v) < 1e-3:
        return 0, None
    return (1 if v > 0 else -1), math.atan(veh.wheelbase * omega / v)


def _side(delta):
    return 0 if abs(delta) < STEER_DEAD else (1 if delta > 0 else -1)


def cmd_text(v, omega, veh):
    sv, delta = cmd_class(v, omega, veh)
    if sv == 0:
        return 'arret'
    side = _side(delta)
    steer = 'roues droites' if side == 0 else 'braquage %s %.0f deg' % ('gauche' if side > 0 else 'droite', abs(_deg(delta)))
    return '%s %.2f m/s, %s' % ('avance' if sv > 0 else 'recul', abs(v), steer)


def cmd_agree(replayed, real, veh):
    """(accord sur le signe de v, accord sur le côté du braquage ou None si non comparable, écart
    de braquage en rad ou None). Même côté = même classe gauche / droit / tout droit (zone morte
    STEER_DEAD), ou braquages à moins de STEER_TOL l'un de l'autre."""
    sv_a, d_a = cmd_class(replayed[0], replayed[1], veh)
    sv_b, d_b = cmd_class(real[0], real[1], veh)
    if sv_a == 0 or sv_b == 0:
        return sv_a == sv_b, None, None
    return sv_a == sv_b, (_side(d_a) == _side(d_b) or abs(d_a - d_b) < STEER_TOL), abs(d_a - d_b)


# ---------------------------------------------------------------------------- règles
def snapshot(nav):
    """État interne du navigateur avant un pas (pour expliquer ensuite la règle déclenchée)."""
    s = SimpleNamespace(**{k: getattr(nav, k, None) for k in SNAP})
    s.n_dead = len(nav.deadends.points) if getattr(nav, 'deadends', None) is not None else 0
    return s


def map_block(nav, kappa, horizon=0.3, ds=0.02, free_max=25):
    """Ce qui limite le recul sur la carte (miroir de GridMap.reverse_free_distance, appelé comme
    dans navigator._reverse_map_room) : première case ni libre ni déjà parcourue sous le bord
    arrière, quand la voiture recule sur l'arc de courbure `kappa`."""
    p, veh, gm, pose = nav.p, nav.veh, nav.gridmap, nav.pose
    if not p.reverse_needs_map:
        return 'carte non exigee'
    if gm is None or pose is None:
        return 'pas de carte ou pas de pose : aucun recul autorise'
    hw = veh.width / 2
    xr = -veh.rear_overhang - p.reverse_map_margin
    x, y, yaw = pose
    s = 0.0
    while s <= horizon + 1e-9:
        if abs(kappa) < 1e-6:
            dx, dy, dth = -s, 0.0, 0.0
        else:
            dth = -kappa * s
            dx, dy = math.sin(dth) / kappa, (1.0 - math.cos(dth)) / kappa
        cx, cy = x + dx * math.cos(yaw) - dy * math.sin(yaw), y + dx * math.sin(yaw) + dy * math.cos(yaw)
        c, sn = math.cos(yaw + dth), math.sin(yaw + dth)
        for v in np.linspace(-hw, hw, 5):
            wx, wy = cx + xr * c - v * sn, cy + xr * sn + v * c
            if (math.floor(wx / VISITED_CELL), math.floor(wy / VISITED_CELL)) in nav.visited:
                continue
            val = gm.value(wx, wy)
            if val < 0 or val > free_max:
                kind = 'INCONNUE' if val < 0 else 'OCCUPEE'
                where = 'gauche' if v > 0.03 else 'droite' if v < -0.03 else 'milieu'
                return 'case %s a %.2f m de recul, bord arriere %s' % (kind, s, where)
        s += ds
    return 'aucune case bloquante sur %.2f m' % horizon


def no_passage_detail(nav, points, pose, gridmap):
    """Pourquoi find_passages ne renvoie rien : profondeur insuffisante ou braquage insuffisant
    (miroir des premières lignes de LocalNavigator.find_passages)."""
    p, veh = nav.p, nav.veh
    strips = analyse_strips(points, veh, p)
    H, depth = strips.headings, strips.depth.copy()
    cut = 0
    if pose is not None and gridmap is not None:
        x, y, yaw = pose
        fx, fy = x + veh.wheelbase * 0.5 * math.cos(yaw), y + veh.wheelbase * 0.5 * math.sin(yaw)
        occ, _ = gridmap.rays_stats(fx, fy, yaw + H, np.minimum(depth, p.lookahead_cap))
        cut = int(((depth >= p.min_passage_depth) & (occ < p.min_passage_depth)).sum())
        depth = np.minimum(depth, occ)
    deep = depth >= p.min_passage_depth
    k = int(np.argmax(depth))
    if not deep.any():
        txt = 'aucune direction n\'a %.2f m de profondeur libre (maximum %.2f m a %+.0f deg)' % (
            p.min_passage_depth, depth[k], _deg(H[k]))
    else:
        need = 2.0 * np.abs(np.sin(H)) / np.maximum(np.minimum(depth, p.lookahead_cap), 1e-3)
        lim = np.where(H >= 0, veh.curvature_limit(1), veh.curvature_limit(-1))
        j = int(np.argmin(np.where(deep, need - lim, np.inf)))  # direction profonde la plus proche du faisable
        txt = ('%d direction(s) assez profonde(s) (de %+.0f a %+.0f deg, la plus profonde %.2f m a %+.0f deg) mais toutes '
               'demandent trop de braquage (au mieux courbure %.2f 1/m a %+.0f deg pour une limite de %.2f)' % (
                   int(deep.sum()), _deg(H[deep].min()), _deg(H[deep].max()), depth[k], _deg(H[k]), need[j], _deg(H[j]), lim[j]))
    if cut:
        txt += ' ; %d direction(s) coupee(s) par un obstacle de la carte' % cut
    return txt


def reverse_checks(nav, pre, points, out, dt):
    """Refait les tests de fin de marche arrière de navigator._turnaround (phase TURN_REVERSE)."""
    p, veh = nav.p, nav.veh
    if pre.straight_rev:
        delta = 0.0
        blocked = pre.phase_dist >= p.straight_reverse_dist
        why = 'recul roues droites termine (%.2f m)' % pre.phase_dist
    else:
        delta = pre.rev_delta if pre.rev_delta is not None else nav._pick_reverse_delta(points)
        blocked = abs(delta) > 1e-6 and _corner_blocked(
            points, veh, rear=True, side=math.copysign(1.0, delta), margin=p.corner_margin
        )
        why = 'coin arriere a moins de corner_margin=%.2f m' % p.corner_margin
    kappa = math.tan(delta) / veh.wheelbase
    room = arc_free(points, veh, kappa, 0.3, p.maneuver_margin, reverse=True)
    map_room = out.info.get('reverse_map_room', float('nan'))
    rc = out.info.get('rear_clear', 10.0)
    conds = []
    if room < p.maneuver_clearance:
        conds.append('recul bloque par le scan (arc libre %.3f m < %.3f)' % (room, p.maneuver_clearance))
    if map_room < p.maneuver_clearance:
        conds.append('recul interdit par la carte (reverse_map_room %.3f m < %.3f : %s)' % (
            map_room, p.maneuver_clearance, map_block(nav, kappa)))
    if pre.phase_dist >= p.reverse_max_dist:
        conds.append('recul maximal atteint (%.2f m >= %.2f)' % (pre.phase_dist, p.reverse_max_dist))
    if rc < p.rear_clearance_min:
        conds.append('arriere trop proche (rear_clear %.2f m < %.2f)' % (rc, p.rear_clearance_min))
    if blocked:
        conds.append(why)
    if pre.timer + dt > 2.0:
        conds.append('phase de plus de 2 s')
    if abs(pre.turn_yaw) > math.radians(100):
        conds.append('cap tourne de plus de 100 deg')
    return delta, room, map_room, conds


def forward_checks(nav, pre, points, dt):
    """Refait les tests de blocage de la marche avant de manœuvre (phase TURN_FORWARD)."""
    p, veh = nav.p, nav.veh
    delta = pre.turn_side * veh.steer_limit(pre.turn_side)
    room = arc_free(points, veh, math.tan(delta) / veh.wheelbase, 0.3, p.maneuver_margin)
    conds = []
    if room < p.maneuver_clearance:
        conds.append('arc avant bloque (libre %.3f m < %.3f)' % (room, p.maneuver_clearance))
    if pre.timer + dt > 2.5:
        conds.append('phase de plus de 2.5 s')
    if _corner_blocked(points, veh, rear=False, side=pre.turn_side, margin=p.corner_margin):
        conds.append('coin avant %s a moins de corner_margin=%.2f m' % ('gauche' if pre.turn_side > 0 else 'droit', p.corner_margin))
    wedged = pre.phase_dist < WEDGE_DIST and pre.rev_dist < WEDGE_DIST
    return room, conds, wedged


def resume_audit(nav, pre, points, passages):
    """Pourquoi la reprise de route (_can_resume) est refusée ou accordée pendant TURN_FORWARD.

    Renvoie un dict : yaw_ok (cap intégré >= 10°), n (passages), n_front (|direction| < 60°),
    n_arc (dont arc libre suffisant), n_dead (parmi eux, refusés pour impasse mémorisée :
    deadend >= 0.5), n_ok (parmi eux, acceptables).
    """
    p, veh = nav.p, nav.veh
    need = min(p.arc_horizon, p.resume_min_free)
    res = dict(yaw_ok=abs(pre.turn_yaw) >= math.radians(10), n=len(passages), n_front=0, n_arc=0, n_dead=0, n_ok=0)
    for q in passages:
        if abs(q.direction) >= math.radians(60):
            continue
        res['n_front'] += 1
        free = arc_free(points, veh, nav.ctrl.kappa_for(q.direction), p.arc_horizon, p.safety_margin)
        if free < need:
            continue
        res['n_arc'] += 1
        if q.deadend >= 0.5:
            res['n_dead'] += 1
        else:
            res['n_ok'] += 1
    return res


def explain(nav, pre, out, points, dt, pose, gridmap):
    """Règle du navigateur qui explique le passage pre.state -> out.state.

    Renvoie (texte, chemin d'arrêt 'S1' | 'S2' | 'S3' | None). Miroir de navigator.py : si le
    navigateur change, ces explications sont à revoir (en cas d'erreur le rejeu continue sans elles).
    """
    p = nav.p
    old, new, info = pre.state, out.state, out.info
    fc, rc = info.get('front_clear', 10.0), info.get('rear_clear', 10.0)
    if old in (DRIVE, STOPPING) and new in (STOPPED, TURN_REVERSE):
        how = 'arret de %.1f s ecoule' % p.stop_before_turnaround
        if old == DRIVE:
            how = 'vitesse nulle depuis plus de %.1f s malgre un passage apparent' % p.stop_before_turnaround
        dead = ''
        if len(nav.deadends.points) > pre.n_dead:
            dead = ' ; impasse memorisee en (%.2f, %.2f)' % nav.deadends.points[-1]
        elif pose is not None:
            dead = ' ; impasse deja en memoire a moins de %.1f m' % nav.deadends.radius
        if new == STOPPED:
            why = []
            if not rc > p.rear_clearance_min:
                why.append('rear_clear %.2f m <= rear_clearance_min %.2f' % (rc, p.rear_clearance_min))
            if not pre.cycles < p.turnaround_max_cycles:
                why.append('cycles %d >= turnaround_max_cycles %d' % (pre.cycles, p.turnaround_max_cycles))
            return 'S1 : %s, manoeuvre refusee (%s)%s' % (how, ' et '.join(why) or '?', dead), 'S1'
        td = info.get('turn_dir', 0.0)
        if abs(td) > 0.1:
            side = 'voie la plus profonde a %+.0f deg' % _deg(td)
        elif abs(pre.last_kappa) > 0.3:
            side = 'virage en cours, courbure %+.2f' % pre.last_kappa
        else:
            side = 'cote le plus degage : gauche %.2f m, droite %.2f m' % (info.get('left_space', 0.0), info.get('right_space', 0.0))
        return '%s -> manoeuvre no %d vers la %s (%s)%s' % (
            how, nav.cycles, 'gauche' if nav.turn_side > 0 else 'droite', side, dead), None
    if old == DRIVE and new == STOPPING:
        if out.passages:
            return 'arret alors que des passages existent', None
        aim = 'pas precedent a vitesse nulle' if pre.stall else 'aucun arc libre >= 0.35 m ni braquage max possible'
        return 'aucun passage : %s ; %s' % (no_passage_detail(nav, points, pose, gridmap), aim), None
    if old == STOPPING and new == DRIVE:
        if info.get('mode') == 'arc':
            return 'toujours aucun passage mais un arc libre (%.2f m) : avance lente' % info.get('arc_free', 0.0), None
        return 'un passage est reapparu avant la fin des %.1f s d\'arret' % p.stop_before_turnaround, None
    if old == STOPPED and new == DRIVE:
        return 'passage profond reapparu (> %.2f m) et front_clear %.2f > stop_distance %.2f' % (
            2 * p.min_passage_depth, fc, p.stop_distance), None
    if old == TURN_REVERSE and new == TURN_FORWARD:
        delta, room, map_room, conds = reverse_checks(nav, pre, points, out, dt)
        kind = 'recul roues droites' if pre.straight_rev else 'recul braque %+.0f deg' % _deg(delta)
        return 'fin du %s apres %.2f m commandes : %s' % (kind, pre.phase_dist, ' ; '.join(conds) or '?'), None
    if old == TURN_FORWARD:
        room, conds, wedged = forward_checks(nav, pre, points, dt)
        dist = 'avance commandee %.2f m, recul precedent %.2f m' % (pre.phase_dist, pre.rev_dist)
        if new == DRIVE:
            if abs(pre.turn_yaw) > math.radians(150) and nav.theta == 0.0:
                return 'reprise : cap tourne de plus de 150 deg et sortie devant (%s)' % dist, None
            return 'reprise : passage hors impasse a %+.0f deg avec un arc libre (%s)' % (_deg(nav.theta), dist), None
        block = ' ; '.join(conds) or '?'
        if new == TURN_REVERSE:
            if wedged and not pre.straight_tried:
                return ('avance bloquee (%s) et voiture coincee (%s) : essai de recul roues droites, '
                        'sans compter d\'essai' % (block, dist)), None
            return 'avance bloquee (%s ; %s) -> essai no %d' % (block, dist, nav.cycles), None
        if new == STOPPED:
            if wedged:
                return 'S2 : avance bloquee (%s) et voiture coincee (%s, seuil %.2f m), recul roues droites deja tente' % (
                    block, dist, WEDGE_DIST), 'S2'
            return 'S3 : avance bloquee (%s ; %s) et cycles %d >= turnaround_max_cycles %d' % (
                block, dist, pre.cycles, p.turnaround_max_cycles), 'S3'
    return '', None


# ---------------------------------------------------------------------------- rejeu
def replay(rec, veh, params, t_from=None, t_to=None, use_map=True):
    """Fait tourner un LocalNavigator neuf sur les scans de `rec`. Renvoie un SimpleNamespace."""
    nz = np.nonzero((np.abs(rec.cmd_v) > 1e-6) | (np.abs(rec.cmd_w) > 1e-6))[0]
    t_first = float(rec.cmd_t[nz[0]]) if nz.size else None
    t_last_cmd = float(rec.cmd_t[-1]) if rec.cmd_t.size else None
    t_start = t_from if t_from is not None else (t_first - START_LEAD if t_first is not None else 0.0)
    t_end = t_to if t_to is not None else (t_last_cmd + 0.15 if t_last_cmd is not None else float(rec.scan_t[-1]))

    slam = twin.SlamModel()
    emu = twin.MapEmulator(map_bounds(rec, veh), slam) if use_map else None
    gm, next_pub, last_int, n_int = None, None, None, 0

    nav = None
    keys = ('t', 'dt', 'state', 'v', 'w', 'x', 'y', 'yaw', 'fc', 'rc', 'n_pass', 'cycles',
            'agree', 'agree_v', 'agree_s', 'd_steer')
    steps = {k: [] for k in keys}
    events, audits, hidden, explain_errors = [], [], 0, 0
    state = DRIVE
    last = SimpleNamespace(out=None, points=None, pose=None)

    for i in range(rec.scan_t.size):
        t = float(rec.scan_t[i])
        if t > t_end:
            break
        dt = 0.1 if i == 0 else max(1e-3, t - float(rec.scan_t[i - 1]))
        pose = rec.slam_pose(t, params.pose_timeout)

        if use_map and pose is not None:  # carte SLAM approchée, construite depuis le début du fichier
            moved = last_int is None or (
                math.hypot(pose[0] - last_int[0], pose[1] - last_int[1]) >= slam.travel
                or abs(_wrap(pose[2] - last_int[2])) >= slam.heading
            )
            if moved:
                emu.integrate(
                    laser_pose(pose, veh), ranges_for_map(rec.scans[i], rec.amin, rec.inc, veh), rec.amin, rec.inc
                )
                last_int, n_int = pose, n_int + 1
            if next_pub is None or t >= next_pub:
                gm, next_pub = emu.snapshot(), t + slam.publish_period
        if t < t_start:
            continue

        if nav is None:  # navigation activée : navigateur neuf, comme au lancement du nœud
            nav = LocalNavigator(veh, params, DeadEndMemory(params.deadend_memory_radius))
            state, t_start = nav.state, t
        points = scan_to_points(rec.scans[i], rec.amin, rec.inc, params.lidar_min_range, RANGE_MAX, veh)
        grid = gm if (use_map and pose is not None) else None  # carte seulement si la pose est dans `map`
        factor = 1.0 if pose is not None else params.degraded_speed_factor
        pre = snapshot(nav)
        out = nav.step(points, dt, pose=pose, gridmap=grid, speed_factor=factor)

        real = rec.cmd_near(t)
        if real is None:
            agree = agree_v = agree_s = d_steer = None
        else:
            agree_v, agree_s, d_steer = cmd_agree((out.v, out.omega), real, veh)
            agree = agree_v and agree_s is not False

        new_state = out.state
        # passage éclair par STOPPED : (DRIVE ou STOPPING) -> STOPPED -> DRIVE dans le même pas
        via_stop = (
            new_state == DRIVE and pre.state in (DRIVE, STOPPING) and out.selected is None
            and out.info.get('mode') != 'arc' and bool(out.passages)
        )
        if new_state != state or via_stop:
            try:
                rule, path = explain(nav, pre, out, points, dt, pose, grid)
            except Exception as e:  # navigateur modifié : on garde la chronologie
                rule, path, explain_errors = 'explication indisponible (%s)' % e, None, explain_errors + 1
            if via_stop:
                hidden += 1
                rule = ('S1 puis reprise dans le meme pas : manoeuvre refusee (rear_clear %.2f m, cycles %d) '
                        'mais un passage profond est visible' % (out.info.get('rear_clear', 10.0), pre.cycles))
                path = 'S1'
            events.append(SimpleNamespace(
                t=t, old=state, new=('(STOPPED) -> ' + new_state) if via_stop else new_state,
                fc=out.info.get('front_clear'), rc=out.info.get('rear_clear'),
                map_room=out.info.get('reverse_map_room'), turn_dir=out.info.get('turn_dir'),
                cycles=nav.cycles, turn_side=nav.turn_side, pose=pose, cmd=real, rule=rule, path=path,
                pre=pre, n_dead=len(nav.deadends.points),
            ))
            state = new_state
        if pre.state == TURN_FORWARD:
            try:
                a = resume_audit(nav, pre, points, out.passages)
                a.update(t=t, cycles=pre.cycles, resumed=new_state == DRIVE)
                audits.append(a)
            except Exception:
                explain_errors += 1

        nan = float('nan')
        row = (t, dt, new_state, out.v, out.omega,
               pose[0] if pose else nan, pose[1] if pose else nan, pose[2] if pose else nan,
               out.info.get('front_clear', 10.0), out.info.get('rear_clear', 10.0), len(out.passages), nav.cycles,
               agree, agree_v, agree_s, d_steer)
        for k, val in zip(keys, row):
            steps[k].append(val)
        last = SimpleNamespace(out=out, points=points, pose=pose)

    return SimpleNamespace(
        nav=nav, steps=steps, events=events, audits=audits, last=last, t_start=t_start, t_end=t_end,
        t_first_cmd=t_first, t_last_cmd=t_last_cmd, n_int=n_int, gridmap=gm, hidden=hidden,
        explain_errors=explain_errors, use_map=use_map,
    )


def agreement(res, rec):
    """Taux d'accord rejeu / commande réelle et première divergence de plus de DIVERGE_MIN s."""
    s = res.steps
    t = np.asarray(s['t'], dtype=float)
    has = np.array([a is not None for a in s['agree']], dtype=bool)
    ok = np.array([bool(a) for a in s['agree']], dtype=bool)
    okv = np.array([bool(a) for a in s['agree_v']], dtype=bool)
    steer = np.array([a is not None for a in s['agree_s']], dtype=bool)
    oks = np.array([bool(a) for a in s['agree_s']], dtype=bool)
    out = SimpleNamespace(
        n=int(has.sum()), rate=float('nan'), rate_v=float('nan'), n_steer=int(steer.sum()), rate_s=float('nan'),
        t_active=None, n_active=0, rate_active=float('nan'), t_div=None, div_len=0.0, div_idx=None, runs=[],
        n_after=0, rate_after=float('nan'), steer_med=float('nan'), steer_p90=float('nan'),
    )
    if out.n == 0:
        return out
    out.rate, out.rate_v = float(ok[has].mean()), float(okv[has].mean())
    if out.n_steer:
        out.rate_s = float(oks[steer].mean())
        ds = np.array([a for a in s['d_steer'] if a is not None], dtype=float)
        out.steer_med, out.steer_p90 = float(np.median(ds)), float(np.percentile(ds, 90))
    nz = np.nonzero(np.abs(rec.cmd_v) > 1e-3)[0]
    if nz.size:  # période où la vraie voiture recevait encore des ordres de mouvement (+ 1 s)
        out.t_active = float(rec.cmd_t[nz[-1]]) + 1.0
        m = has & (t <= out.t_active)
        out.n_active = int(m.sum())
        if out.n_active:
            out.rate_active = float(ok[m].mean())
    period = float(np.median(np.diff(t))) if t.size > 1 else 0.1
    k, n = 0, t.size
    while k < n:  # suites de désaccords consécutifs
        if has[k] and not ok[k]:
            j = k
            while j + 1 < n and has[j + 1] and not ok[j + 1]:
                j += 1
            out.runs.append((float(t[k]), float(t[j] - t[k]) + period, (k + j) // 2))
            k = j + 1
        else:
            k += 1
    for t0, length, mid in out.runs:  # mid : pas du milieu de la suite (le plus représentatif)
        if length > DIVERGE_MIN:
            out.t_div, out.div_len, out.div_idx = t0, length, mid
            break
    if out.t_div is not None and out.t_active is not None:  # le rejeu se resynchronise-t-il ensuite ?
        m = has & (t > out.t_div + out.div_len) & (t <= out.t_active)
        out.n_after = int(m.sum())
        out.rate_after = float(ok[m].mean()) if m.any() else float('nan')
    return out


# ---------------------------------------------------------------------------- essai réel
def real_phases(rec, veh, params):
    """Phases de la vraie voiture déduites de /cmd_vel (réglages de config/nav.yaml, sans --set) :
    ARRET (v = 0), RECUL (v < 0), MANOEUVRE_AV (v = 1,3 x reverse_speed, braquage en butée), AVANCE."""
    v_man = 1.3 * params.reverse_speed
    labels = []
    for v, w in zip(rec.cmd_v, rec.cmd_w):
        if abs(v) < 1e-3:
            labels.append('ARRET')
        elif v < 0:
            labels.append('RECUL')
        else:
            delta = math.atan(veh.wheelbase * w / v)
            lock = min(abs(delta - veh.steer_left), abs(delta + veh.steer_right)) < math.radians(0.6)
            labels.append('MANOEUVRE_AV' if abs(v - v_man) < 2e-3 and lock else 'AVANCE')
    runs, k = [], 0
    while k < len(labels):
        j = k
        while j + 1 < len(labels) and labels[j + 1] == labels[k]:
            j += 1
        t0 = float(rec.cmd_t[k])
        t1 = float(rec.cmd_t[j + 1]) if j + 1 < len(labels) else float(rec.cmd_t[j]) + 0.1
        dts = np.diff(np.append(rec.cmd_t[k:j + 1], t1))
        delta = None
        if labels[k] != 'ARRET':
            delta = float(np.median(np.arctan(veh.wheelbase * rec.cmd_w[k:j + 1] / rec.cmd_v[k:j + 1])))
        runs.append(SimpleNamespace(
            label=labels[k], t0=t0, t1=t1, cmd_dist=float(np.sum(rec.cmd_v[k:j + 1] * dts)), delta=delta,
            wheel_dist=rec.wheel_dist(t0, t1 + 0.2),
            dyaw=rec.slam_yaw_at(t1 + 0.2) - rec.slam_yaw_at(t0),
            dyaw_odom=rec.odom_yaw_at(t1 + 0.2) - rec.odom_yaw_at(t0),
        ))
        k = j + 1
    return runs


def real_pairs(runs, rec):
    """Paires recul + marche avant de manœuvre de la vraie voiture, avec le cap SLAM gagné."""
    pairs, k = [], 0
    while k < len(runs):
        if runs[k].label != 'RECUL':
            k += 1
            continue
        rev, j, fwd = runs[k], k + 1, []
        while j < len(runs) and (
            runs[j].label == 'MANOEUVRE_AV' or (runs[j].label == 'ARRET' and runs[j].t1 - runs[j].t0 < 1.0)
        ):
            if runs[j].label == 'MANOEUVRE_AV':
                fwd.append(runs[j])
            j += 1
        t1 = (fwd[-1].t1 if fwd else rev.t1) + 0.3
        side = 0.0
        if fwd and fwd[0].delta is not None:
            side = math.copysign(1.0, fwd[0].delta)
        elif rev.delta is not None:
            side = -math.copysign(1.0, rev.delta)  # recul braqué à l'opposé du virage voulu
        xa, ya = rec.slam_xy_at(rev.t0)
        xb, yb = rec.slam_xy_at(t1)
        pairs.append(SimpleNamespace(
            t0=rev.t0, t1=t1, rev=rev, fwd=fwd, side=side,
            dyaw=rec.slam_yaw_at(t1) - rec.slam_yaw_at(rev.t0),
            dyaw_odom=rec.odom_yaw_at(t1) - rec.odom_yaw_at(rev.t0),
            shift=math.hypot(xb - xa, yb - ya),
        ))
        k = j
    return pairs


def replay_cycles(res, rec):
    """Manœuvres du rejeu : de chaque entrée en TURN_REVERSE à la suivante (ou à la sortie)."""
    cycles, cur = [], None
    for e in res.events:
        new = e.new.split(' ')[-1]
        if cur is not None and new in (TURN_REVERSE, DRIVE, STOPPED, STOPPING):
            cur.t1, cur.end = e.t, new
            cycles.append(cur)
            cur = None
        if new == TURN_REVERSE:
            straight = e.old == TURN_FORWARD and 'roues droites' in e.rule
            cur = SimpleNamespace(t0=e.t, t1=None, end=None, side=e.turn_side, straight=straight, cycles=e.cycles)
    if cur is not None:
        cur.t1, cur.end = float(res.steps['t'][-1]), 'fin du rejeu'
        cycles.append(cur)
    t = np.asarray(res.steps['t'], dtype=float)
    v = np.asarray(res.steps['v'], dtype=float)
    dt = np.asarray(res.steps['dt'], dtype=float)
    for c in cycles:
        m = (t >= c.t0) & (t < c.t1)
        c.rev_cmd = float(np.sum(np.where(v[m] < 0, -v[m], 0.0) * dt[m]))
        c.fwd_cmd = float(np.sum(np.where(v[m] > 0, v[m], 0.0) * dt[m]))
        c.dyaw = rec.slam_yaw_at(c.t1) - rec.slam_yaw_at(c.t0)
    return cycles


# ---------------------------------------------------------------------------- affichage
def _f(x, fmt='%.2f', none='-'):
    return none if x is None or (isinstance(x, float) and math.isnan(x)) else fmt % x


def print_header(path, rec, params, overrides, res, use_map):
    print('=' * 110)
    print('REJEU %s' % path)
    print('=' * 110)
    print('enregistrement : %.1f s, %d scans (%d faisceaux), %d /cmd_vel, %d poses SLAM, %d /odom' % (
        rec.scan_t[-1], rec.scan_t.size, rec.scans.shape[1], rec.cmd_t.size, rec.slam_t.size, rec.odom_t.size))
    try:
        cfg = twin.CONFIG.relative_to(ROOT).as_posix()
    except ValueError:
        cfg = str(twin.CONFIG)
    print('navigateur     : LocalNavigator actuel (nav_core/navigator.py) + %s' % cfg)
    for cls, key, old, new in overrides:
        print('   --set %s.%s : %s -> %s' % (cls, key, old, new))
    if res.t_first_cmd is None:
        print('ATTENTION : aucune commande /cmd_vel non nulle, rejeu depuis t=%.2f s' % res.t_start)
    else:
        print('essai reel     : 1re commande non nulle a t=%.2f s, dernier /cmd_vel a t=%.2f s' % (
            res.t_first_cmd, res.t_last_cmd))
    print('rejeu          : de t=%.2f a t=%.2f s (%d pas), navigateur neuf (memoire d\'impasses vide, cycles=0)' % (
        res.t_start, res.steps['t'][-1], len(res.steps['t'])))
    if use_map:
        g = res.gridmap
        print('carte          : approximation de /map (twin.MapEmulator), %d scans integres, %dx%d cases de %.3f m' % (
            res.n_int, g.width if g else 0, g.height if g else 0, g.res if g else 0.0))
    else:
        print('carte          : AUCUNE (--no-map) ; reverse_needs_map=%s -> %s' % (
            params.reverse_needs_map,
            'tout recul est refuse (reverse_map_room = 0)' if params.reverse_needs_map else 'recul verifie au scan seul'))
    if res.explain_errors:
        print('ATTENTION : %d explication(s) de regle indisponible(s) (navigateur different de celui attendu)' % res.explain_errors)


def slam_check(rec, res):
    """Compare la rotation vue par le SLAM à celle de l'odométrie (braquage commandé)."""
    t0, t1 = res.t_start, float(res.steps['t'][-1])
    ds, do = rec.slam_yaw_at(t1) - rec.slam_yaw_at(t0), rec.odom_yaw_at(t1) - rec.odom_yaw_at(t0)
    if math.isnan(ds) or math.isnan(do):
        print('cap SLAM       : pas de pose SLAM ou pas d\'odometrie pour le verifier')
        return False
    bad = abs(ds - do) > math.radians(30) and abs(ds - do) > 0.25 * abs(do)
    print('cap SLAM       : rotation pendant le rejeu %+.0f deg au SLAM, %+.0f deg a l\'odometrie (braquage commande)' % (
        _deg(ds), _deg(do)))
    if bad:
        print('ATTENTION : le cap SLAM ne suit pas l\'odometrie (ecart %.0f deg) : sur cet essai la pose SLAM est FAUSSE.' % abs(_deg(ds - do)))
        print('            La carte reconstruite, la memoire d\'impasses et les caps ci-dessous sont a prendre avec reserve.')
    return bad


def print_real(runs):
    print()
    print('--- Ce que la vraie voiture a recu (/cmd_vel) ' + '-' * 64)
    print('    debut    fin   duree  phase         braquage    commande    roues   cap SLAM  cap odom')
    if len(runs) > 40:
        print('    (... %d phases plus anciennes non affichees)' % (len(runs) - 40))
    for r in runs[-40:]:
        if r.label == 'ARRET':
            print('  %7.2f %6.2f %5.1f s  %-12s' % (r.t0, r.t1, r.t1 - r.t0, r.label))
        else:
            print('  %7.2f %6.2f %5.1f s  %-12s %+5.1f deg   %+6.2f m %s m  %s deg %s deg' % (
                r.t0, r.t1, r.t1 - r.t0, r.label, _deg(r.delta), r.cmd_dist, _f(r.wheel_dist, '%+6.2f'),
                _f(_deg(r.dyaw), '%+5.0f'), _f(_deg(r.dyaw_odom), '%+5.0f')))
    n_rev = sum(r.label == 'RECUL' for r in runs)
    n_fwd = sum(r.label == 'MANOEUVRE_AV' for r in runs)
    print('  => %d marche(s) arriere et %d marche(s) avant de manoeuvre reellement commandees' % (n_rev, n_fwd))
    if runs and runs[-1].label == 'ARRET':
        print('  => commande nulle de t=%.2f s jusqu\'a la fin (%.1f s)' % (runs[-1].t0, runs[-1].t1 - runs[-1].t0))


def print_timeline(res, agr, rec, veh):
    print()
    print('--- Chronologie des changements d\'etat du navigateur REJOUE ' + '-' * 50)
    print('  t = s depuis le debut du fichier ; t+ = s depuis le depart du rejeu ; fc / rc = front_clear / rear_clear (m) ;')
    print('  carte = reverse_map_room (m) ; dir = turn_dir (deg) ; cyc = nav.cycles ; cote = nav.turn_side (G/D) ;')
    print('  SLAM(x, y, cap) = pose map->base_link ; reel(v, w) = /cmd_vel enregistre a cet instant')
    marked = agr.t_div is None

    def mark():
        k = agr.div_idx
        s = res.steps
        real = rec.cmd_near(s['t'][k])
        print('%8.2f %+7.2f  >>> PREMIERE DIVERGENCE DE PLUS DE %.1f s (elle dure %.1f s) : rejeu = %s | reel = %s' % (
            agr.t_div, agr.t_div - res.t_start, DIVERGE_MIN, agr.div_len,
            cmd_text(s['v'][k], s['w'][k], veh), cmd_text(real[0], real[1], veh)))
        print('                  >>> a partir d\'ici l\'etat interne rejoue peut differer du vrai : suite INDICATIVE')

    for e in res.events:
        if not marked and e.t >= agr.t_div:
            mark()
            marked = True
        pose = 'SLAM(-)' if e.pose is None else 'SLAM(%.2f,%.2f,%+.0f deg)' % (e.pose[0], e.pose[1], _deg(e.pose[2]))
        cmd = 'reel(-)' if e.cmd is None else 'reel(v=%+.2f,w=%+.2f)' % e.cmd
        print('%8.2f %+7.2f  %-12s -> %-20s fc=%s rc=%s carte=%s dir=%s cyc=%d cote=%s  %s  %s' % (
            e.t, e.t - res.t_start, e.old, e.new, _f(e.fc), _f(e.rc), _f(e.map_room),
            _f(None if e.turn_dir is None else _deg(e.turn_dir), '%+.0f'), e.cycles,
            'G' if e.turn_side > 0 else 'D', pose, cmd))
        if e.rule:
            print('                  regle : %s' % e.rule)
    if not marked:
        mark()
    if not res.events:
        print('  (aucun changement d\'etat : le navigateur rejoue est reste en %s)' % res.steps['state'][-1])


def print_agreement(res, agr, alt=None, agr_alt=None):
    print()
    print('--- Fidelite du rejeu (boucle ouverte) ' + '-' * 71)
    if agr.n == 0:
        print('  aucune commande /cmd_vel a comparer sur la periode rejouee')
        return
    if alt is not None and agr_alt.n:  # même rejeu avec l'autre hypothèse sur la carte
        name = 'SANS carte (--no-map)' if res.use_map else 'AVEC la carte reconstruite (sans --no-map)'
        div = 'aucune divergence' if agr_alt.t_div is None else '1re divergence a t=%.2f s' % agr_alt.t_div
        print('  [autre hypothese, %s : accord %.1f %%, %.1f %% tant que la voiture bouge, %s, etat final %s]' % (
            name, 100 * agr_alt.rate, 100 * agr_alt.rate_active, div, alt.steps['state'][-1]))
        later = agr_alt.t_div is None or (agr.t_div is not None and agr_alt.t_div > agr.t_div + 0.5)
        if agr.t_div is not None and later and agr_alt.rate_active > agr.rate_active:
            print('  [=> cette autre hypothese suit MIEUX la vraie voiture : relancer %s pour le diagnostic]' % (
                'avec --no-map' if res.use_map else 'sans --no-map'))
    print('  a chaque scan, commande rejouee contre le /cmd_vel le plus proche : meme signe de v (avance / arret / recul) et,')
    print('  si les deux roulent, meme cote de braquage (gauche / droit / tout droit a +-%.0f deg, ou ecart < %.0f deg)' % (
        _deg(STEER_DEAD), _deg(STEER_TOL)))
    print('  accord sur tout le rejeu               : %5.1f %% (%d scans compares)' % (100 * agr.rate, agr.n))
    if agr.t_active is not None and agr.n_active:
        print('  accord tant que la vraie voiture bouge : %5.1f %% (%d scans, jusqu\'a t=%.1f s = derniere commande non nulle + 1 s)' % (
            100 * agr.rate_active, agr.n_active, agr.t_active))
        print('     (ensuite les deux sont a l\'arret : cette longue attente gonfle le taux global)')
    print('  signe de v seul : %.1f %% ; cote du braquage seul : %s' % (
        100 * agr.rate_v,
        ('%.1f %% (%d scans ou les deux roulent ; ecart de braquage median %.1f deg, 9e decile %.1f deg)' % (
            100 * agr.rate_s, agr.n_steer, _deg(agr.steer_med), _deg(agr.steer_p90))) if agr.n_steer else '-'))
    n_long = sum(1 for r in agr.runs if r[1] > DIVERGE_MIN)
    print('  desaccords : %d suite(s), dont %d de plus de %.1f s' % (len(agr.runs), n_long, DIVERGE_MIN))
    if agr.t_div is None:
        print('  aucune divergence de plus de %.1f s : le rejeu donne les ordres de la vraie voiture sur toute la periode' % DIVERGE_MIN)
    else:
        print('  PREMIERE divergence de plus de %.1f s : t=%.2f s (t+%.2f), pendant %.1f s' % (
            DIVERGE_MIN, agr.t_div, agr.t_div - res.t_start, agr.div_len))


def print_diagnosis(res, agr, rec, veh, params, runs, pairs, slam_bad):
    nav, s, last, p = res.nav, res.steps, res.last, params
    print()
    print('--- Diagnostic ' + '-' * 95)
    final, t_end = s['state'][-1], s['t'][-1]
    since = t_end
    for k in range(len(s['state']) - 1, -1, -1):
        if s['state'][k] != final:
            break
        since = s['t'][k]
    pose = last.pose
    where = 'pose SLAM inconnue' if pose is None else 'pose SLAM x=%.2f y=%.2f cap=%+.0f deg' % (pose[0], pose[1], _deg(pose[2]))
    print('  Etat final du navigateur rejoue : %s depuis t=%.2f s (t+%.2f), soit pendant les %.1f dernieres secondes ; %s.' % (
        final, since, since - res.t_start, t_end - since, where))
    d, side = nearest_to_body(last.points, veh)
    print('  Au dernier pas : obstacle le plus proche de la carrosserie a %.3f m (%s) ; front_clear=%.2f m, rear_clear=%.2f m.' % (
        d, side, last.out.info.get('front_clear', 10.0), last.out.info.get('rear_clear', 10.0)))

    stops = [e for e in res.events if e.path]
    last_stop = stops[-1] if stops else None
    if final == STOPPED and last_stop is not None:
        e = last_stop
        txt = {
            'S1': 'S1 = arret SANS manoeuvre : a la fin de l\'attente STOPPING la manoeuvre est refusee\n'
                  '       (essais epuises : cycles >= turnaround_max_cycles, ou arriere trop proche : rear_clear <= rear_clearance_min).',
            'S2': 'S2 = voiture "coincee" : marche avant de manoeuvre bloquee alors qu\'aucune des deux phases n\'a\n'
                  '       parcouru %.0f cm (phase_dist et rev_dist < %.2f m, distances COMMANDEES et non mesurees) et que le\n'
                  '       recul roues droites a deja ete tente.' % (100 * WEDGE_DIST, WEDGE_DIST),
            'S3': 'S3 = essais epuises : marche avant de manoeuvre bloquee avec cycles >= turnaround_max_cycles.',
        }[e.path]
        print('  Regle d\'arret (dernier passage a STOPPED, t=%.2f s) : %s' % (e.t, txt))
        print('       detail : %s' % e.rule)
        print('       etat interne juste avant : etat=%s, cycles=%d/%d, phase_dist=%.3f m, rev_dist=%.3f m, straight_tried=%s, turn_yaw=%+.1f deg' % (
            e.pre.state, e.pre.cycles, p.turnaround_max_cycles, e.pre.phase_dist, e.pre.rev_dist, e.pre.straight_tried,
            _deg(e.pre.turn_yaw)))
        if len(stops) > 1:
            print('       (%d passages a STOPPED pendant le rejeu : %s)' % (
                len(stops), ', '.join('%s a t=%.1f' % (x.path, x.t) for x in stops)))
    elif final == STOPPED:
        print('  Etat STOPPED mais aucune transition vers STOPPED n\'a ete vue dans la periode rejouee.')
    else:
        print('  Le navigateur rejoue ne finit PAS en STOPPED : aucune regle d\'arret S1/S2/S3 a designer.')
        if stops:
            print('  (passages a STOPPED pendant le rejeu : %s)' % ', '.join('%s a t=%.1f' % (x.path, x.t) for x in stops))

    # --- essais de manœuvre du rejeu
    cycles = replay_cycles(res, rec)
    counted = [c for c in cycles if not c.straight]
    moved = [c for c in cycles if c.rev_cmd + c.fwd_cmd > 0.01]
    print('  Essais de manoeuvre (rejeu) : nav.cycles=%d sur turnaround_max_cycles=%d ; %d entree(s) en TURN_REVERSE '
          '(%d essai(s) compte(s) + %d recul(s) roues droites), dont %d avec un deplacement commande.' % (
              nav.cycles, p.turnaround_max_cycles, len(cycles), len(counted), len(cycles) - len(counted), len(moved)))
    if cycles:
        print('     no   debut    fin  cote  recul cmd  avance cmd  cap SLAM gagne  vers le cote voulu  issue')
        first = max(0, len(cycles) - 12)
        if first:
            print('     (... %d manoeuvre(s) plus ancienne(s) non affichee(s))' % first)
        for k, c in enumerate(cycles[first:], 1 + first):
            print('    %3d  %6.2f %6.2f   %s     %5.2f m     %5.2f m      %s deg          %s deg  %s%s' % (
                k, c.t0, c.t1, 'G' if c.side > 0 else 'D', c.rev_cmd, c.fwd_cmd, _f(_deg(c.dyaw), '%+6.1f'),
                _f(_deg(c.dyaw * c.side), '%+6.1f'), c.end, ' (recul roues droites)' if c.straight else ''))
        g = [c.dyaw * c.side for c in moved if not math.isnan(c.dyaw)]
        if g:
            print('     => cap SLAM gagne par manoeuvre rejouee avec deplacement : %+.1f deg en moyenne vers le cote voulu' % _deg(sum(g) / len(g)))
        print('     (boucle ouverte : ces phases ne sont celles de la vraie voiture que la ou le rejeu ne diverge pas)')
    # --- paires réelles
    if pairs:
        print('  Manoeuvres REELLES (d\'apres /cmd_vel) et cap gagne par paire recul + avance (cap SLAM) :')
        print('     no   debut    fin  cote  recul cmd / roues   avance cmd / roues   cap SLAM  vers le cote voulu  cap odom  deplacement SLAM')
        gains = []
        for k, q in enumerate(pairs, 1):
            fcmd = sum(f.cmd_dist for f in q.fwd)
            fwh = sum(f.wheel_dist for f in q.fwd) if q.fwd else float('nan')
            gain = q.dyaw * q.side
            gains.append(gain)
            print('    %3d  %6.2f %6.2f   %s    %+5.2f / %s m     %+5.2f / %s m  %s deg          %s deg  %s deg  %.2f m' % (
                k, q.t0, q.t1, 'G' if q.side > 0 else 'D', q.rev.cmd_dist, _f(q.rev.wheel_dist, '%+5.2f'), fcmd,
                _f(fwh, '%+5.2f'), _f(_deg(q.dyaw), '%+6.1f'), _f(_deg(gain), '%+6.1f'),
                _f(_deg(q.dyaw_odom), '%+6.1f'), q.shift))
        g = [x for x in gains if not math.isnan(x)]
        if g:
            print('     => gain net moyen par paire reelle : %+.1f deg vers le cote voulu (%d paire(s))%s' % (
                _deg(sum(g) / len(g)), len(g), ' [cap SLAM faux sur cet essai]' if slam_bad else ''))
    else:
        print('  Manoeuvres REELLES : aucune marche arriere dans /cmd_vel (la vraie voiture n\'a jamais recule).')

    # --- impasses mémorisées
    pts = nav.deadends.points
    print('  Impasses memorisees (nav.deadends.points, rayon %.1f m, repere carte) : %d' % (nav.deadends.radius, len(pts)))
    for k, (x, y) in enumerate(pts, 1):
        ev = next((e for e in res.events if e.n_dead >= k), None)
        dist = '' if pose is None else ', a %.2f m de la pose finale' % math.hypot(x - pose[0], y - pose[1])
        print('     %d : (%.2f, %.2f)%s%s' % (k, x, y, ' ajoutee a t=%.2f s' % ev.t if ev else '', dist))
    if pts:
        print('     (un passage recoit deadend >= 0.5 quand son extremite est a moins de %.2f m d\'un de ces points)' % (1.5 * nav.deadends.radius))

    # --- passages vus à la fin
    out = last.out
    print('  Passages vus au dernier pas (t=%.2f s) : %d' % (t_end, len(out.passages)))
    for q in out.passages:
        flags = []
        if q.deadend >= 0.5:
            flags.append('deadend >= 0.5 : REFUSE pour reprendre la route en manoeuvre')
        if abs(q.direction) >= math.radians(60):
            flags.append('hors +-60 deg')
        print('     direction %+4.0f deg [%+.0f..%+.0f], profondeur %.2f m, largeur %.2f m, deadend=%.2f, score=%+.2f%s' % (
            _deg(q.direction), _deg(q.lo), _deg(q.hi), q.depth, q.width, q.deadend, q.score,
            ('  <- ' + ' ; '.join(flags)) if flags else ''))
    if final == STOPPED:
        deep = max((q.depth for q in out.passages), default=0.0)
        fc = out.info.get('front_clear', 10.0)
        why = []
        if not out.passages:
            why.append('aucun passage')
        elif not deep > 2 * p.min_passage_depth:
            why.append('passage le plus profond %.2f m <= 2 x min_passage_depth = %.2f m' % (deep, 2 * p.min_passage_depth))
        if not fc > p.stop_distance:
            why.append('front_clear %.2f m <= stop_distance %.2f m' % (fc, p.stop_distance))
        print('     En STOPPED le navigateur ne repart que si un passage de plus de %.2f m existe ET front_clear > %.2f m '
              '(deadend n\'y est pas regarde).' % (2 * p.min_passage_depth, p.stop_distance))
        print('     Ici il reste arrete car : %s.' % (' ; '.join(why) or 'rien (condition remplie au dernier pas : il repartirait)'))

    # --- rôle de la mémoire d'impasses pendant les manœuvres
    aud = res.audits
    if aud:
        t_turn = max((e.t for e in res.events if e.old in (DRIVE, STOPPING) and e.new == TURN_REVERSE), default=aud[0]['t'])
        last_sel = [a for a in aud if a['t'] >= t_turn]
        print('  Reprise de route pendant les marches avant de manoeuvre (TURN_FORWARD) : a chaque pas, y avait-il un passage devant')
        print('  (+-60 deg) avec un arc libre, et qu\'est-ce qui l\'a fait refuser ?')
        for label, sel in (('toutes les manoeuvres', aud), ('derniere manoeuvre  ', last_sel)):
            if not sel or (sel is last_sel and len(last_sel) == len(aud)):
                continue
            dead_only = sum(1 for a in sel if a['yaw_ok'] and a['n_dead'] > 0 and a['n_ok'] == 0 and not a['resumed'])
            dead_yaw = sum(1 for a in sel if not a['yaw_ok'] and a['n_dead'] > 0 and a['n_ok'] == 0)
            yaw_only = sum(1 for a in sel if not a['yaw_ok'] and a['n_ok'] > 0)
            no_arc = sum(1 for a in sel if a['n_arc'] == 0 and a['n'] > 0)
            none = sum(1 for a in sel if a['n'] == 0)
            print('     %s (%3d pas) : %d refuses pour deadend >= 0.5 seul ; %d pour deadend >= 0.5 et cap tourne < 10 deg ; '
                  '%d pour cap tourne < 10 deg seul ;' % (label, len(sel), dead_only, dead_yaw, yaw_only))
            print('     %s             %d sans arc libre suffisant ; %d sans aucun passage ; %d reprise(s) accordee(s)' % (
                ' ' * len(label), no_arc, none, sum(1 for a in sel if a['resumed'])))
        if any(a['n_dead'] > 0 and a['n_ok'] == 0 and not a['resumed'] for a in aud):
            print('     => OUI : des passages utilisables vus pendant les manoeuvres ont ete rejetes a cause de deadend >= 0.5.')
        else:
            print('     => NON : aucun passage utilisable n\'a ete rejete a cause de deadend >= 0.5 pendant les manoeuvres.')
    else:
        print('  Reprise de route : aucun pas en TURN_FORWARD dans le rejeu, donc aucun passage rejete pour deadend >= 0.5 en manoeuvre.')
    if res.hidden:
        print('  Remarque : %d passage(s) eclair par STOPPED (S1 puis reprise dans le meme pas).' % res.hidden)

    # --- confiance
    print('  Confiance :')
    if agr.n == 0:
        print('     pas de commande reelle a comparer : diagnostic NON verifie.')
    elif agr.t_div is None:
        print('     le rejeu donne les memes ordres que la vraie voiture (accord %.1f %%, %.1f %% tant qu\'elle bouge, aucune divergence'
              ' de plus de %.1f s) :' % (100 * agr.rate, 100 * agr.rate_active, DIVERGE_MIN))
        print('     la regle designee ci-dessus est tres probablement celle qui a arrete la vraie voiture.')
    else:
        stop_t = last_stop.t if (final == STOPPED and last_stop is not None) else None
        print('     le rejeu DIVERGE de la vraie voiture a t=%.2f s pendant %.1f s (accord global %.1f %%, %.1f %% tant qu\'elle bouge).' % (
            agr.t_div, agr.div_len, 100 * agr.rate, 100 * agr.rate_active))
        if stop_t is not None and stop_t < agr.t_div:
            print('     L\'arret rejoue (t=%.2f s) est anterieur a cette divergence : la regle designee reste fiable.' % stop_t)
        else:
            if agr.n_after:
                print('     Apres cette divergence : accord de %.0f %% sur les %d scans restants jusqu\'a t=%.1f s -> %s.' % (
                    100 * agr.rate_after, agr.n_after, agr.t_active,
                    'le rejeu redonne ensuite les ordres reels' if agr.rate_after >= 0.9
                    else 'le rejeu ne retrouve PAS les ordres reels'))
            print('     Tout ce qui suit cette divergence, dont la regle d\'arret ci-dessus, est seulement INDICATIF :')
            print('     en boucle ouverte, minuteries, essais et cap integre du navigateur rejoue ne sont plus ceux du vrai.')
    real_stop = runs[-1].t0 if runs and runs[-1].label == 'ARRET' else None
    if real_stop is not None:
        rep = next((e.t for e in reversed(res.events) if e.new == STOPPED), None)
        if rep is not None and final == STOPPED:
            print('     vraie voiture : commande nulle definitive a t=%.2f s ; rejeu : STOPPED a t=%.2f s (ecart %+.1f s).' % (
                real_stop, rep, rep - real_stop))
        else:
            print('     vraie voiture : commande nulle definitive a t=%.2f s ; rejeu : etat final %s.' % (real_stop, final))
    n_real = sum(r.label == 'RECUL' for r in runs)
    n_rep = sum(1 for c in cycles if c.rev_cmd > 0.01)
    if n_rep > n_real:
        print('     marches arriere : %d dans le rejeu contre %d reellement commandee(s) : la vraie voiture s\'est vu REFUSER des reculs'
              % (n_rep, n_real))
        print('     que le rejeu autorise%s.' % (
            ' ; la carte reconstruite est plus permissive que la vraie /map (comparer avec --no-map)' if res.use_map else ''))
    elif n_rep < n_real:
        print('     marches arriere : %d dans le rejeu contre %d reellement commandee(s) : la vraie voiture a pu reculer la ou le rejeu'
              % (n_rep, n_real))
        print('     refuse%s.' % (' (sans carte, tout recul est refuse : comparer sans --no-map)' if not res.use_map else
                                 ' ; la carte reconstruite est plus restrictive que la vraie /map'))
    if slam_bad:
        print('     cap SLAM faux sur cet essai : pose, carte, impasses et caps gagnes sont douteux.')
    print('     Rappel : navigateur et reglages ACTUELS, carte approchee ; s\'ils different de ceux du jour de l\'essai, le rejeu aussi.')


# ---------------------------------------------------------------------------- figure
def make_plot(path, rec, res, agr, veh, title):
    """Trajectoire SLAM colorée par état rejoué, sur les points LiDAR cumulés ; lieu de l'arrêt."""
    import matplotlib

    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle, Polygon

    s = res.steps
    t = np.asarray(s['t'], dtype=float)
    x, y, yaw = (np.asarray(s[k], dtype=float) for k in ('x', 'y', 'yaw'))
    states = np.asarray(s['state'])
    fig, ax = plt.subplots(figsize=(12, 8.5))

    # nuage : scans replacés dans le repère carte par la pose SLAM (un scan tous les 10 cm / 6°)
    px, py, ref = [], [], None
    for i in range(rec.scan_t.size):
        ti = float(rec.scan_t[i])
        if ti < res.t_start - 2.0 or ti > t[-1]:
            continue
        pose = rec.slam_pose(ti)
        if pose is None:
            continue
        if ref is not None and math.hypot(pose[0] - ref[0], pose[1] - ref[1]) < 0.10 and abs(_wrap(pose[2] - ref[2])) < 0.10:
            continue
        ref = pose
        a, b = world_points(rec, i, pose, veh, 3.5)
        px.append(a)
        py.append(b)
    if px:
        ax.scatter(np.concatenate(px), np.concatenate(py), s=1.5, c='0.55', linewidths=0,
                   label='points LiDAR cumulés (pose SLAM)')

    colors = {DRIVE: 'tab:green', STOPPING: 'tab:orange', TURN_REVERSE: 'tab:red', TURN_FORWARD: 'tab:blue', STOPPED: 'k'}
    ok = np.isfinite(x)
    ax.plot(x[ok], y[ok], '-', color='0.3', lw=0.6, zorder=2)
    for st, col in colors.items():
        m = ok & (states == st)
        if m.any():
            ax.scatter(x[m], y[m], s=14, c=col, zorder=3, label='%s (%d pas)' % (st, int(m.sum())))
    if ok.any():
        k0, k1 = int(np.nonzero(ok)[0][0]), int(np.nonzero(ok)[0][-1])
        ax.plot(x[k0], y[k0], 'o', ms=9, mfc='none', mec='tab:green', mew=2, zorder=4, label='départ du rejeu')
        c, sn = math.cos(yaw[k1]), math.sin(yaw[k1])
        body = [(veh.front_overhang, veh.width / 2), (-veh.rear_overhang, veh.width / 2),
                (-veh.rear_overhang, -veh.width / 2), (veh.front_overhang, -veh.width / 2)]
        poly = [(x[k1] + u * c - v * sn, y[k1] + u * sn + v * c) for u, v in body]
        ax.add_patch(Polygon(poly, closed=True, fill=False, ec='k', lw=1.5, zorder=5))
        ax.plot([x[k1], x[k1] + veh.front_overhang * c], [y[k1], y[k1] + veh.front_overhang * sn], '-',
                color='k', lw=1.5, zorder=5)
        ks = k1
        while ks > 0 and states[ks - 1] == states[k1]:
            ks -= 1
        ax.plot(x[k1], y[k1], '*', ms=16, mfc='gold', mec='k', zorder=6,
                label='fin : %s depuis t=%.1f s (carrosserie tracée,\nétoile = essieu arrière)' % (states[k1], t[ks]))
    if agr.t_div is not None and np.isfinite(x[agr.div_idx]):
        ax.plot(x[agr.div_idx], y[agr.div_idx], 'D', ms=9, mfc='none', mec='magenta', mew=2, zorder=6,
                label='1re divergence rejeu / réel (t=%.1f s)' % agr.t_div)
    for k, (dx, dy) in enumerate(res.nav.deadends.points):
        ax.plot(dx, dy, 'x', ms=10, mew=2.5, color='crimson', zorder=6, label='impasse mémorisée' if k == 0 else None)
        ax.add_patch(Circle((dx, dy), 1.5 * res.nav.deadends.radius, fill=False, ec='crimson', ls='--', lw=0.9,
                            label='zone deadend ≥ 0,5 (passages refusés en manœuvre)' if k == 0 else None))

    if ok.any():
        m = 1.3
        ax.set_xlim(np.nanmin(x) - m, np.nanmax(x) + m)
        ax.set_ylim(np.nanmin(y) - m, np.nanmax(y) + m)
    ax.set_aspect('equal')
    ax.grid(True, lw=0.3)
    ax.set_xlabel('x carte (m)')
    ax.set_ylabel('y carte (m)')
    ax.set_title(title, fontsize=10)
    ax.legend(loc='upper left', bbox_to_anchor=(1.01, 1.0), fontsize=8, framealpha=0.9)
    out = Path(path)
    out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out, dpi=130, bbox_inches='tight')
    plt.close(fig)
    return out


# ---------------------------------------------------------------------------- programme
def main(argv=None):
    try:  # ne jamais planter sur un caractère que la console ne sait pas afficher
        sys.stdout.reconfigure(errors='replace')
    except (AttributeError, ValueError):
        pass
    ap = argparse.ArgumentParser(description='Rejeu hors ligne d\'un essai reel dans le navigateur (boucle ouverte).')
    ap.add_argument('rec', help='enregistrement .npz de tools/record_run.py')
    ap.add_argument('--set', dest='sets', action='append', default=[], nargs='+', metavar='cle=valeur',
                    help='remplace un champ de NavParams / VehicleParams (type de la valeur actuelle)')
    ap.add_argument('--from', dest='t_from', type=float, default=None, metavar='T',
                    help='depart du rejeu, en s depuis le debut du fichier (defaut : 1re commande non nulle - 0.3 s)')
    ap.add_argument('--to', dest='t_to', type=float, default=None, metavar='T',
                    help='fin du rejeu en s (defaut : dernier /cmd_vel, fin de la navigation reelle)')
    ap.add_argument('--plot', default=None, metavar='sortie.png', help='trajectoire SLAM coloree par etat rejoue')
    ap.add_argument('--no-map', dest='no_map', action='store_true', help='rejeu sans carte (gridmap=None)')
    args = ap.parse_args(argv)

    path = Path(args.rec)
    if not path.is_file():
        raise SystemExit('fichier introuvable : %s' % path)
    rec = Recording(path)
    veh0, p0 = twin.load_config()
    veh, params = copy.deepcopy(veh0), copy.deepcopy(p0)
    overrides = apply_overrides(veh, params, [x for group in args.sets for x in group])
    use_map = not args.no_map

    res = replay(rec, veh, params, args.t_from, args.t_to, use_map)
    if res.nav is None:
        raise SystemExit('aucun scan entre t=%.2f et t=%.2f s : rien a rejouer' % (res.t_start, res.t_end))
    agr = agreement(res, rec)
    runs = real_phases(rec, veh0, p0)
    pairs = real_pairs(runs, rec)
    # même rejeu avec l'autre hypothèse sur la carte, pour situer la fidélité (une ligne de résumé)
    alt = replay(rec, veh, params, args.t_from, args.t_to, not use_map)
    agr_alt = agreement(alt, rec)

    print_header(path.as_posix(), rec, params, overrides, res, use_map)
    slam_bad = slam_check(rec, res)
    print_real(runs)
    print_timeline(res, agr, rec, veh)
    print_agreement(res, agr, alt, agr_alt)
    print_diagnosis(res, agr, rec, veh, params, runs, pairs, slam_bad)
    if args.plot:
        title = '%s : rejeu%s, état final %s, accord %s%s' % (
            path.name, '' if use_map else ' sans carte', res.steps['state'][-1],
            ('%.0f %%' % (100 * agr.rate)) if agr.n else '-', ' (cap SLAM faux)' if slam_bad else '')
        out = make_plot(args.plot, rec, res, agr, veh, title)
        print()
        print('figure : %s' % out.as_posix())
    return 0


if __name__ == '__main__':
    sys.exit(main())
