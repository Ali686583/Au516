"""Auto-tests du banc de simulation : pistes (nav_core/tracks.py), jumeau numérique
(nav_core/twin.py) et banc en ligne de commande (tools/bench_nav.py).

On vérifie ici le BANC lui-même (géométrie des pistes, modèles du LiDAR, de la carte et de la
voiture, détection des contacts, comptage des tours...), pas la qualité de la navigation.
Durée totale : moins d'une minute, sans ROS.

    python3 -m pytest test/test_twin.py -v      (sur le Pi)
    python test/test_twin.py                    (sans pytest : OK / ECHEC par test, code 1 si échec)
"""

import contextlib
import dataclasses
import io
import math
import os
import sys
import tempfile
import time
import traceback
from types import SimpleNamespace

import numpy as np

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
for _path in (ROOT, os.path.join(ROOT, 'tools')):
    if _path not in sys.path:
        sys.path.insert(0, _path)

import bench_nav  # noqa: E402
from au516_nav.nav_core import tracks, twin  # noqa: E402
from au516_nav.nav_core.geometry import scan_to_points  # noqa: E402
from au516_nav.nav_core.sim2d import Car  # noqa: E402

VEH, PARAMS = twin.load_config()  # réglages de la vraie voiture (config/nav.yaml)


# ---------------------------------------------------------------------------- outils
class ScriptedNav:
    """Navigateur de test : applique une loi (pose estimée, temps) -> (v, omega) sans lire le scan."""

    def __init__(self, law):
        self.law, self.state, self.t = law, 'DRIVE', 0.0

    def step(self, points, dt, pose=None, gridmap=None, speed_factor=1.0):
        v, omega = self.law(pose, self.t)
        self.t += dt
        return SimpleNamespace(v=v, omega=omega, theta=0.0, state=self.state, info={})


def scripted(law):
    """Fabrique de navigateur pour run_twin(make_nav=...)."""
    return lambda veh, params: ScriptedNav(law)


def segments_distance(points, segments):
    """Distance mini entre des points (N, 2) et des segments de mur (x1, y1, x2, y2)."""
    pts = np.atleast_2d(np.asarray(points, dtype=float))
    seg = np.asarray(segments, dtype=float).reshape(-1, 4)
    a, ab = seg[:, :2], seg[:, 2:] - seg[:, :2]
    l2 = np.maximum((ab ** 2).sum(axis=1), 1e-12)
    t = np.clip(((pts[:, None, :] - a[None]) * ab[None]).sum(axis=2) / l2[None], 0.0, 1.0)
    return float(np.linalg.norm(pts[:, None, :] - (a[None] + t[..., None] * ab[None]), axis=2).min())


def clearance_brute(poly, segments, step=0.001):
    """Dégagement par force brute : contour de la voiture échantillonné tous les mm."""
    pts = []
    for k in range(4):
        a, b = poly[k], poly[(k + 1) % 4]
        n = int(math.ceil(np.linalg.norm(b - a) / step))
        pts.append(a + (b - a) * np.linspace(0.0, 1.0, n, endpoint=False)[:, None])
    return segments_distance(np.concatenate(pts), segments)


def beam_degrees(n, angle_min, angle_inc):
    """Direction de chaque faisceau dans le repère de la voiture (0 = avant, + = gauche), en degrés."""
    a = angle_min + angle_inc * np.arange(n) + VEH.laser_yaw
    return np.degrees((a + math.pi) % (2 * math.pi) - math.pi)


def centre_line(track, per_corner=16, spacing=0.02):
    """Ligne médiane d'une boucle loop_track(corner_gap=1) : contour de l'îlot décalé de w/2,
    dans le sens de marche de la piste. Renvoie les points (N, 2), espacés de ~2 cm."""
    a_len, b_len = 2 * track.center[0], 2 * track.center[1]
    r = track.width / 2
    pts = []
    for k, (cx, cy) in enumerate(((a_len, 0.0), (a_len, b_len), (0.0, b_len), (0.0, 0.0))):
        a0 = -math.pi / 2 + k * math.pi / 2
        pts += [(cx + r * math.cos(a), cy + r * math.sin(a))
                for a in np.linspace(a0, a0 + math.pi / 2, per_corner)]
    pts = np.array(pts)
    dense = []
    for i in range(len(pts)):
        a, b = pts[i], pts[(i + 1) % len(pts)]
        n = max(1, int(np.linalg.norm(b - a) / spacing))
        dense += [a + (b - a) * j / n for j in range(n)]
    dense = np.array(dense)
    return dense[::-1] if track.cw else dense


def follow_centre(track, v=0.4, lookahead=0.30):
    """Loi de commande : poursuite d'un point de la ligne médiane, `lookahead` m plus loin."""
    path = centre_line(track)
    ahead = int(round(lookahead / 0.02))

    def law(pose, t):
        x, y, yaw = pose
        i = int(np.argmin(np.hypot(path[:, 0] - x, path[:, 1] - y)))
        tx, ty = path[(i + ahead) % len(path)]
        alpha = math.atan2(ty - y, tx - x) - yaw
        kappa = 2.0 * math.sin(alpha) / max(math.hypot(tx - x, ty - y), 0.05)
        return v, v * kappa

    return law


def path_length(path):
    return float(np.linalg.norm(np.diff(path, axis=0, append=path[:1]), axis=1).sum())


# ---------------------------------------------------------------------------- pistes
def test_piste_depart_au_milieu_du_couloir():
    """Au départ, la voiture a (largeur - 0,20) / 2 de chaque côté, pour toutes les pistes."""
    for kind in tracks.KINDS:
        for width in (0.36, 0.40, 0.45, 0.55):
            for cw in (True, False):
                track = tracks.make_track(kind, width, cw=cw)
                assert track.cw is cw and abs(track.width - width) < 1e-9, track.name
                assert abs(track.start[2] - (math.pi if cw else 0.0)) < 1e-12, track.name
                clear = track.world().clearance(Car(VEH, *track.start).polygon())
                expected = (width - VEH.width) / 2
                assert abs(clear - expected) < 1e-3, (track.name, clear, expected)


def test_piste_contours_fermes_et_bornes():
    """Murs sans trou (chaque extrémité de segment est partagée) et bornes englobantes."""
    for kind in tracks.KINDS:
        track = tracks.make_track(kind, 0.45, cw=True)
        seg = np.asarray(track.segments, dtype=float).reshape(-1, 4)
        ends = np.round(np.concatenate((seg[:, :2], seg[:, 2:])), 6)
        _, counts = np.unique(ends, axis=0, return_counts=True)
        assert np.all(counts % 2 == 0), (track.name, 'contour ouvert')
        x0, y0, x1, y1 = track.bounds
        assert x0 == seg[:, [0, 2]].min() and x1 == seg[:, [0, 2]].max(), track.name
        assert y0 == seg[:, [1, 3]].min() and y1 == seg[:, [1, 3]].max(), track.name
        assert x0 < track.center[0] < x1 and y0 < track.center[1] < y1, track.name
    try:
        tracks.make_track('inconnue', 0.45)
    except ValueError:
        pass
    else:
        raise AssertionError('make_track doit refuser une piste inconnue')


def ray_distance(origin, direction, segments):
    """Distance le long de la demi-droite (origine, direction unitaire) jusqu'au premier segment."""
    seg = np.asarray(segments, dtype=float).reshape(-1, 4)
    e, w = seg[:, 2:] - seg[:, :2], seg[:, :2] - np.asarray(origin, dtype=float)
    den = direction[0] * e[:, 1] - direction[1] * e[:, 0]
    with np.errstate(divide='ignore', invalid='ignore'):
        t = (w[:, 0] * e[:, 1] - w[:, 1] * e[:, 0]) / den
        u = (w[:, 0] * direction[1] - w[:, 1] * direction[0]) / den
    hit = (np.abs(den) > 1e-12) & (t > 0) & (u >= -1e-9) & (u <= 1 + 1e-9)
    return float(np.where(hit, t, np.inf).min())


def corner_gaps(track):
    """Pour chaque coin de l'îlot (début des 4 premiers segments) d'une boucle : passage mesuré
    sur la diagonale du coin jusqu'au mur extérieur, et plus courte distance au mur extérieur."""
    outer = track.segments[4:]
    diagonal, nearest = [], []
    for seg in track.segments[:4]:
        corner = np.array(seg[:2], dtype=float)
        away = np.sign(corner - np.array(track.center)) / math.sqrt(2)  # vers l'extérieur du virage
        diagonal.append(ray_distance(corner, away, outer))
        nearest.append(segments_distance(corner, outer))
    return diagonal, nearest


def test_piste_passage_au_coin():
    """Passage au coin, sur la diagonale : pince (85 % de la largeur) < arc (100 %) < carre (141 %).
    Seule la piste 'pince' resserre le couloir (plus courte distance îlot <-> mur extérieur)."""
    for width in (0.40, 0.50):
        gap = {}
        expected = (('pince', 0.85, 0.85), ('arc', 1.0, 1.0), ('carre', math.sqrt(2), 1.0))
        for kind, ratio, narrowest in expected:
            for cw in (True, False):
                diagonal, nearest = corner_gaps(tracks.make_track(kind, width, cw=cw))
                assert max(abs(d - ratio * width) for d in diagonal) < 3e-3, (kind, width, diagonal)
                assert max(abs(d - narrowest * width) for d in nearest) < 3e-3, (kind, width, nearest)
            gap[kind] = diagonal
        assert max(gap['pince']) < min(gap['arc']) and max(gap['arc']) < min(gap['carre']), gap


# ---------------------------------------------------------------------------- dégagement
def test_degagement_egal_a_la_force_brute():
    """SegWorld.clearance = distance carrosserie <-> murs mesurée par échantillonnage fin ;
    0 dès que la carrosserie coupe un mur."""
    rng = np.random.default_rng(5)
    n_free = n_hit = 0
    for kind in ('carre', 'pince', 'D'):
        track = tracks.make_track(kind, 0.45, cw=True)
        world = track.world()
        x0, y0, x1, y1 = track.bounds
        for _ in range(60):
            car = Car(VEH, rng.uniform(x0, x1), rng.uniform(y0, y1), rng.uniform(-math.pi, math.pi))
            poly = car.polygon()
            clear = world.clearance(poly)
            if world.collides(poly):
                n_hit += 1
                assert clear == 0.0, (track.name, car.x, car.y, car.yaw, clear)
            else:
                n_free += 1
                brute = clearance_brute(poly, track.segments)
                # la force brute ne peut que surestimer, de moins d'un demi-pas d'échantillonnage
                assert -1e-9 <= brute - clear <= 1e-3, (track.name, car.x, car.y, car.yaw, clear, brute)
    assert n_free >= 20 and n_hit >= 20, (n_free, n_hit)  # les deux cas sont bien couverts


def test_degagement_coin_d_ilot_et_mur_traverse():
    """Coin d'îlot face au flanc de la voiture (entre deux points du contour) : distance exacte.
    Carrosserie à cheval sur un mur : 0."""
    track = tracks.make_track('carre', 0.45, cw=True)  # coin extérieur carré : loin de la voiture
    world = track.world()
    corner = np.array([1.4, 0.0])  # coin bas-droit de l'îlot
    diag = np.array([1.0, -1.0]) / math.sqrt(2)  # du coin de l'îlot vers le coin extérieur
    yaw = math.pi / 4  # flanc gauche de la voiture perpendiculaire à la diagonale, face au coin
    mid = (VEH.front_overhang - VEH.rear_overhang) / 2  # milieu de la carrosserie devant l'essieu
    for gap in (0.05, 0.012, -0.02):
        # décalée de 2 cm le long de son axe : le coin n'est en face d'aucun point d'échantillonnage
        heading = np.array([math.cos(yaw), math.sin(yaw)])
        cx, cy = corner + (gap + VEH.width / 2) * diag - (mid + 0.02) * heading
        clear = world.clearance(Car(VEH, cx, cy, yaw).polygon())
        assert abs(clear - max(gap, 0.0)) < 1e-9, (gap, clear)
    x, y, yaw = track.start
    assert world.clearance(Car(VEH, x, y + 0.20, yaw).polygon()) == 0.0  # flanc dans le mur de l'îlot
    assert world.clearance(Car(VEH, x, y - 0.20, yaw).polygon()) == 0.0  # flanc dans le mur extérieur


# ---------------------------------------------------------------------------- LiDAR
def test_lidar_aveugle_a_l_arriere():
    """Aucun retour dans le secteur masqué par la carrosserie (±25° autour de l'arrière) ;
    les faisceaux de l'avant et des côtés sont conservés et mesurent la bonne distance."""
    width = 0.45
    for cw in (True, False):
        track = tracks.make_track('carre', width, cw=cw)
        world = track.world()
        rng = np.random.default_rng(1)
        # LiDAR idéal : distances exactes devant et sur les côtés
        r, amin, inc, lpose = twin.LidarModel(noise=0.0, dropout=0.0).scan(world, track.start, VEH, rng)
        assert r.size == 720
        deg = beam_degrees(r.size, amin, inc)
        blind = np.abs(deg) >= 155.0
        assert 90 <= blind.sum() <= 110 and not np.isfinite(r[blind]).any()
        assert np.isfinite(r[np.abs(deg) < 119.0]).all()  # piste fermée : tout le reste revient
        front = (0.7 + width) - VEH.laser_x  # du LiDAR au mur du fond, dans les deux sens
        for target, expected in ((0.0, front), (90.0, width / 2), (-90.0, width / 2)):
            i = int(np.argmin(np.abs(deg - target)))
            assert abs(r[i] - expected) < 1e-3, (cw, target, r[i], expected)
        expected_pose = Car(VEH, *track.start).laser_pose()
        assert max(abs(a - b) for a, b in zip(lpose, expected_pose)) < 1e-12
        # LiDAR réel (bruit, pertes) : l'arrière reste aveugle, l'avant et les côtés restent vus
        lidar = twin.LidarModel()
        partial = (deg >= -130.0) & (deg < -120.0)  # secteur masqué 8 fois sur 10
        lost = 0
        for _ in range(30):
            r, amin, inc, _ = lidar.scan(world, track.start, VEH, rng)
            assert not np.isfinite(r[blind]).any()
            assert np.isfinite(r[np.abs(deg) <= 110.0]).mean() > 0.90
            lost += int((~np.isfinite(r[partial])).sum())
            pts = scan_to_points(r, amin, inc, PARAMS.lidar_min_range, lidar.r_max, VEH)
            bearing = np.degrees(np.arctan2(pts[:, 1], pts[:, 0] - VEH.laser_x))  # vu du LiDAR
            assert pts.shape[0] > 500 and np.abs(bearing).max() < 155.0 + 1e-6
            behind = (pts[:, 0] < -VEH.rear_overhang) & (np.abs(pts[:, 1]) < VEH.width / 2)
            assert not behind.any()  # rien dans le prolongement de la voiture vers l'arrière
            assert (pts[:, 0] > VEH.front_overhang).any()  # devant, à gauche et à droite : vus
            assert (pts[:, 1] > 0.15).any() and (pts[:, 1] < -0.15).any()
        assert 0.65 < lost / (30.0 * partial.sum()) < 0.95


# ---------------------------------------------------------------------------- carte SLAM émulée
def test_carte_apres_un_scan():
    """Après un scan depuis le départ : libre devant, occupé sur les murs, inconnu derrière."""
    width = 0.45
    for cw in (True, False):
        track = tracks.make_track('carre', width, cw=cw)
        slam = twin.SlamModel()
        emu = twin.MapEmulator(track.bounds, slam)
        empty = emu.snapshot()
        assert empty.res == slam.resolution == 0.025 and np.all(empty.grid == -1)  # rien vu : tout inconnu
        rng = np.random.default_rng(2)
        r, amin, inc, lpose = twin.LidarModel().scan(track.world(), track.start, VEH, rng)
        emu.integrate(lpose, r, amin, inc)
        gm = emu.snapshot()
        assert set(np.unique(gm.grid).tolist()) == {-1, 0, 100}
        x, y, yaw = track.start
        c, s = math.cos(yaw), math.sin(yaw)

        def cell(u, v):  # valeur de la carte au point (u devant, v à gauche) du repère voiture
            return gm.value(x + c * u - s * v, y + s * u + c * v)

        # devant le LiDAR, dans l'axe : libre
        assert all(cell(u, 0.0) == 0 for u in np.arange(0.25, 0.95, 0.0125)), 'devant : libre'
        # murs : de chaque côté du LiDAR, et au fond du couloir (1,15 m devant l'essieu arrière)
        assert cell(VEH.laser_x, width / 2 + 0.005) == 100 and cell(VEH.laser_x, -width / 2 - 0.005) == 100
        assert cell(VEH.laser_x, width / 2 - 0.06) == 0 and cell(VEH.laser_x, -width / 2 + 0.06) == 0
        wall = 0.7 + width
        assert any(cell(u, 0.0) == 100 for u in np.arange(wall - 0.04, wall + 0.04, 0.0125)), 'mur du fond'
        # derrière la voiture (secteur aveugle) : inconnu
        for v in (-0.05, 0.0, 0.05):
            assert all(cell(u, v) == -1 for u in np.arange(-0.07, -0.60, -0.0125)), 'derriere : inconnu'


# ---------------------------------------------------------------------------- pose estimée
def test_pose_estimee_recalage():
    """PoseEstimator : recalage dû après 20 cm ou 0,15 rad ; correct() ramène la pose vraie."""
    slam = twin.SlamModel()
    est = twin.PoseEstimator(VEH, slam, (1.0, 2.0, 0.5))
    assert est.pose == (1.0, 2.0, 0.5) and not est.due()
    for _ in range(19):  # 19 cm en ligne droite : pas encore
        est.predict(0.1, 0.0, 0.1)
    assert not est.due()
    for _ in range(2):  # 21 cm : recalage dû
        est.predict(0.1, 0.0, 0.1)
    assert est.due()
    assert abs(math.hypot(est.x - 1.0, est.y - 2.0) - 0.21) < 1e-9 and abs(est.yaw - 0.5) < 1e-12
    rng = np.random.default_rng(0)
    true = (1.3, 2.2, 0.6)
    err = est.correct(true, rng)
    assert all(abs(p - (q + e)) < 1e-12 for p, q, e in zip(est.pose, true, err))
    assert abs(err[0]) < 5 * slam.sigma_xy and abs(err[1]) < 5 * slam.sigma_xy
    assert abs(err[2]) < 5 * slam.sigma_yaw
    assert not est.due()  # la référence est la pose recalée
    # rotation presque sur place : c'est le cap (modèle bicyclette sur le braquage commandé) qui déclenche
    rate = 0.05 * math.tan(0.3) / VEH.wheelbase  # rad/s
    yaw0, h = est.yaw, 0.02
    steps = int(slam.heading / (rate * h))
    for _ in range(steps):
        est.predict(0.05, 0.3, h)
    assert abs((est.yaw - yaw0) - steps * rate * h) < 1e-9 and not est.due()
    for _ in range(2):
        est.predict(0.05, 0.3, h)
    assert est.due() and math.hypot(est.x - est.ref[0], est.y - est.ref[1]) < slam.travel
    # sans bruit, le recalage rend exactement la pose vraie
    exact = twin.PoseEstimator(VEH, twin.SlamModel(sigma_xy=0.0, sigma_yaw=0.0), (0.0, 0.0, 0.0))
    assert exact.correct((0.5, -0.2, 3.0), rng) == (0.0, 0.0, 0.0)
    assert max(abs(p - q) for p, q in zip(exact.pose, (0.5, -0.2, 3.0))) < 1e-12
    # erreur d'échelle des codeurs
    scaled = twin.PoseEstimator(VEH, twin.SlamModel(odom_scale=1.1), (0.0, 0.0, 0.0))
    scaled.predict(1.0, 0.0, 0.1)
    assert abs(scaled.x - 0.11) < 1e-12 and scaled.y == 0.0


# ---------------------------------------------------------------------------- voiture
def test_vitesse_quantifiee_par_le_pico():
    """CarModel.target_speed : consigne arrondie à l'unité Pico, bornée à [-10, 50] unités."""
    cm = twin.CarModel()
    k = cm.k_v
    assert cm.target_speed(0.0) == 0.0 and cm.target_speed(0.4 * k) == 0.0  # moins d'une demi-unité
    previous = -1.0
    for v in np.linspace(-0.3, 1.2, 301):
        out = cm.target_speed(v)
        units = out / (k * (cm.gain_fwd if out > 0 else cm.gain_rev))
        assert abs(units - round(units)) < 1e-9, (v, units)  # nombre entier d'unités
        assert cm.units_min <= round(units) <= cm.units_max, (v, units)
        assert abs(round(units) - min(max(v / k, cm.units_min), cm.units_max)) <= 0.5 + 1e-9, (v, units)
        assert out >= previous - 1e-12  # monotone
        previous = out
    assert abs(cm.target_speed(0.22) - 14 * k * cm.gain_fwd) < 1e-12  # 0,22 m/s = 14,16 unités
    assert abs(cm.target_speed(9.9) - cm.units_max * k * cm.gain_fwd) < 1e-12
    assert abs(cm.target_speed(-9.9) - cm.units_min * k * cm.gain_rev) < 1e-12
    dead = twin.CarModel(dead_units=5)  # sous le seuil de démarrage : la voiture ne bouge pas
    assert dead.target_speed(4 * k) == 0.0 and dead.target_speed(-4 * k) == 0.0
    assert dead.target_speed(5 * k) > 0.0 and dead.target_speed(-5 * k) < 0.0
    # voiture tirée au hasard : reproductible pour une graine, dans les plages annoncées
    a, b, c = (twin.CarModel.sample(np.random.default_rng(seed)) for seed in (7, 7, 8))
    assert a == b and a != c
    assert 1.0 <= a.gain_fwd <= 1.3 and 0.9 <= a.gain_rev <= 1.15 and 0.08 <= a.tau_v <= 0.2
    assert 2.0 <= a.steer_rate <= 4.0 and a.cmd_delay in (0.02, 0.04, 0.06) and 0.92 <= a.yaw_gain <= 1.03


# ---------------------------------------------------------------------------- run_twin
def test_run_twin_deterministe():
    """Même graine : même essai, au bit près. Autre graine : autre départ, autre trajectoire."""
    track = tracks.make_track('arc', 0.50, cw=False)
    a, b, c = (twin.run_twin(track, duration=6.0, seed=seed) for seed in (3, 3, 4))
    keys = ('t', 'x', 'y', 'yaw', 'v', 'delta', 'v_cmd', 'state', 'clearance', 'ex', 'ey')
    assert set(a.hist) == set(keys) | {'segments'}
    assert all(len(a.hist[k]) == 60 for k in keys)  # un point par scan (10 Hz)
    assert a.outcome == 'fin' and a.t_end == 6.0  # laps=None : on roule toute la durée
    for k in keys:
        assert a.hist[k] == b.hist[k], k
    assert a.events == b.events
    for name in ('outcome', 't_end', 'laps', 'reverses', 'contacts', 'min_clearance', 'max_idle',
                 'final_state'):
        assert getattr(a, name) == getattr(b, name), name
    assert a.hist['x'] != c.hist['x'] and a.hist['yaw'] != c.hist['yaw']
    assert max(a.hist['v']) > 0.1  # la voiture a bien roulé
    light = twin.run_twin(track, duration=6.0, seed=3, keep_hist=False)  # sans historique : même essai
    assert all(len(light.hist[k]) == 0 for k in keys)
    assert (light.laps, light.min_clearance, light.final_state) == (a.laps, a.min_clearance, a.final_state)


def test_fonce_dans_le_mur():
    """Navigateur qui roule tout droit vers le mur du fond : un contact, pas de traversée du mur,
    puis voiture déclarée immobile."""
    width = 0.45
    track = tracks.make_track('carre', width, cw=True)  # départ cap à l'ouest, mur du fond à x = -width
    world = track.world()
    for jitter in (False, True):
        straight = scripted(lambda pose, t: (0.2, 0.0))
        res = twin.run_twin(track, duration=30.0, laps=1, seed=0, make_nav=straight, idle_timeout=3.0,
                            jitter=jitter)
        assert res.outcome == 'immobile', res.outcome
        assert res.contacts >= 1 and res.contact_time > 2.0, (res.contacts, res.contact_time)
        assert res.min_clearance < 0.005 and res.max_idle >= 3.0
        assert res.t_end < 10.0 and res.reverses == 0 and abs(res.laps) < 0.3
        h = res.hist
        front = np.array(h['x']) + VEH.front_overhang * np.cos(h['yaw'])  # pare-chocs avant
        assert front.min() >= -width - 1e-9, front.min()  # jamais au-delà du mur
        assert front.min() < -width + 0.02  # mais bien arrivé contre lui
        for k in range(len(h['t'])):  # la carrosserie ne coupe jamais un mur
            assert not world.collides(Car(VEH, h['x'][k], h['y'][k], h['yaw'][k]).polygon()), h['t'][k]
        assert min(h['clearance']) >= 0.0 and h['clearance'][-1] < 0.005
        assert max(h['v']) > 0.2 and abs(h['v'][-1]) < 0.05  # arrêtée par le mur


def test_immobile_apres_le_delai():
    """Navigateur qui ne bouge pas : 'immobile' dès que idle_timeout est écoulé."""
    track = tracks.make_track('arc', 0.45, cw=False)
    res = twin.run_twin(track, duration=30.0, laps=1, seed=0, make_nav=scripted(lambda pose, t: (0.0, 0.0)),
                        idle_timeout=2.0)
    assert res.outcome == 'immobile'
    assert abs(res.t_end - 2.0) <= 0.1 + 1e-9 and res.max_idle >= 2.0 - 1e-9
    assert res.contacts == 0 and res.reverses == 0 and abs(res.laps) < 1e-9 and res.lap_times == []
    assert abs(res.min_clearance - (0.45 - VEH.width) / 2) < 0.04  # départ décalé de 3 cm, 3° au plus
    assert res.final_state == 'DRIVE' and res.stop_cause == ''


def test_marches_arriere_comptees():
    """Une marche arrière = un passage en vitesse négative ; un arrêt au milieu ne la recompte pas."""
    track = tracks.loop_track(width=0.9, cw=False)

    def law(pose, t):  # avant, arrière, avant, arrière - arrêt - arrière (la même), avant
        phases = ((1.0, 0.15), (2.0, -0.12), (3.0, 0.15), (3.5, -0.12), (4.0, 0.0), (4.5, -0.12))
        return next((v for end, v in phases if t < end - 1e-9), 0.15), 0.0

    res = twin.run_twin(track, duration=6.0, seed=0, make_nav=scripted(law), jitter=False)
    assert res.reverses == 2, res.reverses
    assert res.contacts == 0 and res.outcome == 'fin' and min(res.hist['v']) < -0.05


def test_comptage_des_tours():
    """Suivi de la ligne médiane d'une boucle large (couloir de 0,9 m) : les tours sont comptés
    dans les deux sens, avec le bon temps au tour."""
    for cw in (True, False):
        track = tracks.loop_track(width=0.9, cw=cw)
        law = follow_centre(track, v=0.4)
        lap_time = path_length(centre_line(track)) / twin.CarModel().target_speed(0.4)  # ~15 s
        # durée libre (laps=None) : un tour et demi
        res = twin.run_twin(track, duration=1.5 * lap_time, seed=2, make_nav=scripted(law))
        assert res.outcome == 'fin' and res.contacts == 0, (cw, res.outcome, res.contacts)
        assert 1.2 < res.laps < 1.8, (cw, res.laps)
        assert len(res.lap_times) == 1, (cw, res.lap_times)
        assert abs(res.lap_times[0] - lap_time) < 0.15 * lap_time, (cw, res.lap_times, lap_time)
        assert res.reverses == 0 and res.max_idle < 1.0
        # un tour demandé : l'essai s'arrête dès qu'il est bouclé
        one = twin.run_twin(track, duration=3 * lap_time, laps=1, seed=2, make_nav=scripted(law),
                            keep_hist=False)
        assert one.outcome == 'ok' and 1.0 <= one.laps < 1.05, (cw, one.outcome, one.laps)
        assert one.lap_times == [one.t_end] and abs(one.t_end - res.lap_times[0]) < 1e-9
        # durée trop courte pour le tour demandé : 'temps'
        short = twin.run_twin(track, duration=5.0, laps=1, seed=2, make_nav=scripted(law), keep_hist=False)
        assert short.outcome == 'temps' and 0.1 < short.laps < 0.6 and short.lap_times == []


# ---------------------------------------------------------------------------- ancien bug
def test_coin_etroit_tour_boucle():
    """Défaut vu sur la piste réelle (corrigé par le planificateur de manœuvres, nav_core/planner.py) :
    sur la boucle 'arc' de 0,45 m en sens horaire (graine 1), la voiture restait bloquée au premier
    virage. Elle doit maintenant boucler le tour en 60 s, sans contact (45,5 s mesurées le 2026-12-14)."""
    track = tracks.make_track('arc', 0.45, cw=True)
    res = twin.run_twin(track, duration=60.0, laps=1, seed=1, keep_hist=False)
    assert res.outcome == 'ok' and res.contacts == 0, (res.outcome, res.laps, res.t_end, res.contacts)


# ---------------------------------------------------------------------------- banc (tools/bench_nav.py)
def _first_field(obj, kind):
    """Nom du premier champ de `obj` dont la valeur est exactement du type `kind` (None si aucun)."""
    return next((f.name for f in dataclasses.fields(obj) if type(getattr(obj, f.name)) is kind), None)


def test_banc_reglages_set():
    """--set : conversion dans le type du paramètre (réel, entier, booléen, tuple), clé inconnue
    refusée. Les champs de NavParams sont pris d'après leur type, pas d'après leur nom."""
    name = {kind: _first_field(PARAMS, kind) for kind in (float, int, bool, tuple)}
    assert name[float] is not None
    expected = {name[float]: 0.123}
    overrides = ['%s=0.123' % name[float]]
    bad = ['inconnu=1', name[float], '%s=abc' % name[float], 'nav.width=0.3', 'autre.%s=0.2' % name[float],
           'vehicle.%s=0.2' % name[float]]
    if name[int]:
        expected[name[int]] = 12
        overrides.append('nav.%s=12' % name[int])
        bad.append('%s=1.5' % name[int])
    if name[bool]:
        expected[name[bool]] = not getattr(PARAMS, name[bool])
        overrides.append('%s=%s' % (name[bool], 'oui' if expected[name[bool]] else 'false'))
        bad.append('%s=peut-etre' % name[bool])
    if name[tuple]:
        expected[name[tuple]] = tuple(0.5 + k for k in range(len(getattr(PARAMS, name[tuple]))))
        overrides.append('%s=%s' % (name[tuple], ','.join('%g' % v for v in expected[name[tuple]])))
        bad.append('%s=%s' % (name[tuple], ','.join(['1'] * (len(expected[name[tuple]]) + 1))))
    veh, params = bench_nav.build_config(overrides + ['vehicle.width=0.21', 'max_steer=0.3'])
    for key, value in expected.items():
        assert getattr(params, key) == value and type(getattr(params, key)) is type(value), key
    assert veh.width == 0.21 and veh.max_steer == 0.3
    for item in bad:
        try:
            bench_nav.build_config([item])
        except ValueError:
            pass
        else:
            raise AssertionError('reglage %r accepte a tort' % item)
    assert bench_nav.build_config() == (VEH, PARAMS)  # sans réglage : config/nav.yaml tel quel


def _row(kind, width, sens, seed, **kw):
    row = dict(kind=kind, width=width, dir=sens, seed=seed, track='t', outcome='ok', t_end=63.0, laps=3.0,
               lap_times='20;41;63', reverses=6, contacts=0, contact_time=0.0, min_clearance=0.03,
               max_idle=2.0, final_state='DRIVE', stop_cause='', nav_ms_moy=8.0, nav_ms_p99=25.0,
               nav_ms_max=30.0, n_events=4, wall_s=1.0)
    row.update(kw)
    return row


def test_banc_synthese_et_seuil():
    """Tableau de synthèse et verdict du SEUIL 2 sur des essais fabriqués."""
    stuck = dict(outcome='immobile', laps=0.1, lap_times='', t_end=40.0, max_idle=20.0, reverses=8,
                 final_state='STOPPED', stop_cause='essais de manoeuvre epuises (8)')
    slow = dict(outcome='temps', laps=2.5, lap_times='60;120', t_end=150.0, max_idle=5.0)
    touch = dict(contacts=1, min_clearance=0.0)
    rows = []
    for s in range(20):
        # arc 0,45 : 38 essais réussis sur 40 = 95 %, juste au seuil
        rows.append(_row('arc', 0.45, 'H', s))
        rows.append(_row('arc', 0.45, 'AH', s, **(slow if s < 2 else {})))
        # carre 0,45 : 37 sur 40 = 92,5 % réussis
        rows.append(_row('carre', 0.45, 'H', s, **(slow if s < 3 else {})))
        rows.append(_row('carre', 0.45, 'AH', s))
        # pince 0,40 : tous réussis mais 3 essais sur 40 touchent un mur
        rows.append(_row('pince', 0.40, 'H', s, **(touch if s < 3 else {})))
        rows.append(_row('pince', 0.40, 'AH', s))
        # varie 0,50 : tous réussis, mais un essai est resté 16 s immobile
        rows.append(_row('varie', 0.50, 'H', s))
        rows.append(_row('varie', 0.50, 'AH', s, max_idle=16.0 if s == 7 else 2.0))
    rows += [_row('D', 0.36, 'H', s, **stuck) for s in range(3)]  # couloir < 0,40 m : hors seuil
    summary = bench_nav.summarise(rows)
    by = {(s['kind'], s['dir']): s for s in summary}
    assert [s['runs'] for s in summary] == [20] * 8 + [3]
    full = by[('arc', 'H')]
    assert full['pct_ok'] == 100.0 and full['pct_sans_contact'] == 100.0 and full['seuil2'] == 'PASSE'
    assert full['t_tour_med'] == 21.0 and full['marches_arriere_par_tour_med'] == 2.0  # tours de 20, 21, 22 s
    assert full['tours_med'] == 3.0 and full['echec_frequent'] == '' and full['n_echecs'] == 0
    part = by[('arc', 'AH')]
    assert part['pct_ok'] == 90.0 and part['seuil2'] == 'PASSE'
    assert part['echec_frequent'] == 'temps / DRIVE (2/20)'
    assert by[('carre', 'H')]['pct_ok'] == 85.0
    assert by[('carre', 'H')]['seuil2'] == 'ECHEC' and by[('carre', 'AH')]['seuil2'] == 'ECHEC'  # même cas
    hit = by[('pince', 'H')]
    assert hit['pct_ok'] == 100.0 and hit['pct_sans_contact'] == 85.0 and hit['seuil2'] == 'ECHEC'
    assert hit['degagement_min'] == 0.0 and hit['degagement_med'] == 0.03
    assert by[('varie', 'AH')]['immobilisation_max'] == 16.0 and by[('varie', 'AH')]['seuil2'] == 'ECHEC'
    lost = by[('D', 'H')]
    assert lost['seuil2'] == 'hors seuil' and lost['pct_ok'] == 0.0 and lost['immobilisation_max'] == 20.0
    assert lost['echec_frequent'] == 'immobile / STOPPED / essais de manoeuvre epuises (3/3)'
    assert math.isnan(lost['t_tour_med']) and math.isnan(lost['marches_arriere_par_tour_med'])
    ok, failing, judged = bench_nav.seuil2(rows)
    assert not ok and judged == 4, (ok, judged)
    assert [name for name, _ in failing] == ['carre 0.45', 'pince 0.40', 'varie 0.50'], failing
    reasons = dict(failing)
    assert len(reasons['carre 0.45']) == 1 and reasons['carre 0.45'][0].startswith('92 % reussis')
    assert 'H 85 %' in reasons['carre 0.45'][0] and 'AH 100 %' in reasons['carre 0.45'][0]
    assert len(reasons['pince 0.40']) == 1 and 'sans contact' in reasons['pince 0.40'][0]
    assert len(reasons['varie 0.50']) == 1 and 'immobilise' in reasons['varie 0.50'][0]
    gate = bench_nav.format_gate(rows)
    assert 'SEUIL 2 : ECHEC' in gate and 'SEUIL 2 : PASSE' not in gate
    good = [r for r in rows if r['kind'] == 'arc']
    assert bench_nav.seuil2(good) == (True, [], 1) and 'SEUIL 2 : PASSE' in bench_nav.format_gate(good)
    narrow = [r for r in rows if r['kind'] == 'D']
    assert not bench_nav.seuil2(narrow)[0]  # aucun cas jugé : le seuil n'est pas tenu
    assert 'SEUIL 2 : ECHEC' in bench_nav.format_gate(narrow)
    table = bench_nav.format_table(summary)
    assert len(table.splitlines()) == 2 + len(summary) and table.isascii()
    assert bench_nav.format_by_direction(rows).isascii()
    variants = ({}, slow, stuck, touch, dict(max_idle=16.0))
    flags = [bench_nav.is_failure(_row('arc', 0.45, 'H', 0, **kw)) for kw in variants]
    assert flags == [False, True, True, True, True]


def test_banc_bout_en_bout():
    """bench_nav.main : essais en parallèle (2 processus), fichiers CSV et figures écrits."""
    try:
        import matplotlib  # noqa: F401
        plots = []
    except ImportError:  # pas de matplotlib sur cette machine : le banc tourne sans figures
        plots = ['--no-plots']
    with tempfile.TemporaryDirectory() as tmp:
        text = io.StringIO()
        with contextlib.redirect_stdout(text):
            code = bench_nav.main(['--kinds', 'arc', '--widths', '0.50', '--dirs', 'H,AH', '--seeds', '1',
                                   '--duration', '2', '--jobs', '2', '--label', 'essai', '--out', tmp]
                                  + plots)
        assert code == 0
        out = text.getvalue()
        assert out.isascii() and 'SEUIL 2 : ECHEC' in out and '[2/2]' in out, out
        files = set(os.listdir(tmp))
        assert {'runs.csv', 'summary.csv', 'resume.txt'} <= files, files
        if not plots:
            assert {'arc_50cm.png', 'summary.png'} <= files, files
        with open(os.path.join(tmp, 'runs.csv'), encoding='utf-8') as f:
            lines = f.read().splitlines()
        assert lines[0].split(',') == list(bench_nav.RUN_FIELDS) and len(lines) == 3
        assert lines[1].startswith('arc,0.5,H,0,boucle_arc_50_H,temps,2,')
        assert lines[2].startswith('arc,0.5,AH,0,boucle_arc_50_AH,temps,2,')
        with open(os.path.join(tmp, 'summary.csv'), encoding='utf-8') as f:
            assert len(f.read().splitlines()) == 3
    row = bench_nav.run_case('inconnue', 0.5, True, 0, duration=1.0)  # erreur signalée, pas d'exception
    assert row['outcome'] == 'erreur' and 'piste inconnue' in row['stop_cause'] and bench_nav.is_failure(row)


# ---------------------------------------------------------------------------- lancement sans pytest
if __name__ == '__main__':
    if hasattr(sys.stdout, 'reconfigure'):
        sys.stdout.reconfigure(errors='replace')
    tests = [(name, fn) for name, fn in list(globals().items()) if name.startswith('test_') and callable(fn)]
    failed, t_all = [], time.perf_counter()
    for name, fn in tests:
        t0 = time.perf_counter()
        try:
            fn()
        except Exception:  # noqa: BLE001 - on veut le bilan de tous les tests
            failed.append(name)
            print('ECHEC  %-45s (%.1f s)' % (name, time.perf_counter() - t0), flush=True)
            print(''.join('       ' + line for line in traceback.format_exc().splitlines(True)), flush=True)
        else:
            print('OK     %-45s (%.1f s)' % (name, time.perf_counter() - t0), flush=True)
    print('%d test(s), %d echec(s), %.1f s' % (len(tests), len(failed), time.perf_counter() - t_all))
    sys.exit(1 if failed else 0)
