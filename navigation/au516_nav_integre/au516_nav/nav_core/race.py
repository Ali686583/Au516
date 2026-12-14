"""
Trajectoire de course pour les tours 2 et suivants (sans dépendance ROS).

Tour 1 : la navigation réactive (LocalNavigator) fait le tour pendant que SLAM construit la
carte, et RaceLine enregistre les poses dans le repère map. Le tour est terminé quand la voiture
revient près de son point de départ après avoir tourné d'environ 360°.

Les murs vus par le LiDAR pendant le tour 1 sont aussi mémorisés (grille de 5 cm).

Tours suivants : le chemin du tour 1 est rééchantillonné, lissé, puis écarté des murs mémorisés
(le lissage coupe les virages et rapproche le chemin des coins intérieurs) ; sa courbure donne
un profil de vitesse (v <= sqrt(a_lat / |courbure|), freinage et accélération anticipés sur le
tour) et la voiture le suit en pure pursuit.

Recalage : la pose SLAM peut glisser de plusieurs dizaines de cm en quelques tours (couloirs sans
repère dans le sens de la marche). À chaque scan des tours suivants, le scan est donc recalé par
ICP sur les murs mémorisés au tour 1 : trajectoire, murs et pose restent dans le même repère.

La navigation réactive reste le garde-fou. La commande de course n'est appliquée que si :
  * la pose vient du SLAM (repère map) et la voiture est à moins de max_offset de la trajectoire ;
  * la direction visée est dans un passage libre trouvé par LocalNavigator ;
  * les block_horizon prochains mètres de trajectoire sont dégagés (sinon la navigation réactive
    reprend la main assez tôt pour contourner un obstacle apparu depuis le tour 1) ;
  * aucun obstacle n'est proche devant (front_clear) ;
  * le navigateur est en mode DRIVE (pas de demi-tour en cours).
Sinon la commande réactive est appliquée telle quelle. La vitesse de course est en plus bornée
par la distance libre dans la direction visée (on doit pouvoir s'arrêter avant l'obstacle).
"""

from dataclasses import dataclass, replace
import math
import multiprocessing

import numpy as np

from .control import clamp
from .raceline_opt import curvature_closed, optimize_raceline, resample_closed

RACE = 'RACE'


@dataclass
class RaceParams:
    enabled: bool = False  # false : comportement d'origine (navigation réactive à chaque tour)
    v_max: float = 0.75  # m/s sur la trajectoire (la voiture plafonne vers 0,81 m/s)
    a_lat_max: float = 0.9  # accélération latérale max dans les virages (m/s²)
    a_max: float = 0.8  # accélération (m/s²)
    d_max: float = 1.2  # décélération utilisée pour anticiper les virages (m/s²)
    lookahead_min: float = 0.35  # pure pursuit : L_d = lookahead_min + lookahead_gain * v
    lookahead_gain: float = 0.5
    spacing: float = 0.05  # pas de la trajectoire (m)
    smooth_window: float = 0.6  # largeur du lissage (m)
    wall_clearance: float = 0.27  # distance visée entre la trajectoire et les murs du tour 1 (m)
    min_lap_length: float = 6.0  # un tour fait au moins cette longueur (m)
    close_radius: float = 0.6  # retour au départ à moins de cette distance (m)
    max_offset: float = 0.30  # écart à la trajectoire au-delà duquel on repasse en réactif (m)
    stop_margin: float = 0.25  # distance gardée devant un obstacle dans la direction visée (m)
    # Obstacle à moins de (demi-largeur + nav.safety_margin + side_margin) de la trajectoire dans
    # les side_horizon mètres qui viennent : vitesse limitée à nav.v_narrow
    side_margin: float = 0.05
    side_horizon: float = 1.0
    block_horizon: float = 3.0  # obstacle sur la trajectoire avant ces mètres : retour au réactif
    # "Sur la trajectoire" = à moins de block_clearance des flancs de la voiture (petite marge :
    # les murs du tour 1 peuvent être décalés de quelques cm)
    block_clearance: float = 0.05
    icp_iterations: int = 4  # recalage du scan sur les murs du tour 1 (0 = désactivé)
    icp_max_dist: float = 0.25  # appariement scan / mur au-delà de cette distance ignoré (m)
    icp_min_points: int = 40  # en dessous : recalage refusé, on garde le précédent
    icp_max_step: float = 0.05  # correction maximale par scan (m), évite les sauts
    # Trajectoire optimisée entre les murs du tour 1 (raceline_opt.py).
    # false : ancienne méthode (chemin du tour 1 lissé puis écarté des murs)
    optimize: bool = True
    opt_max_shift: float = 0.8  # écart max au chemin du tour 1 (m)
    opt_spacing: float = 0.10  # pas des points pendant l'optimisation (m)
    # compromis courbure / longueur essayés ; on garde le meilleur temps au tour théorique
    opt_mus: tuple = (1.0, 4.0, 16.0, 64.0)
    opt_outer: int = 2  # optimisations successives (normales et bornes recalculées)
    opt_iterations: int = 800  # itérations du gradient projeté par optimisation


def _wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def _grip_left(v, curv, a_lat_max):
    """
    Part de l'accélération longitudinale encore disponible (cercle d'adhérence).

    Tourner consomme v²·|courbure| de l'adhérence latérale ; freiner ou accélérer ne peut
    utiliser que le reste : a_long <= a_long_max * sqrt(1 - (a_lat / a_lat_max)²).
    """
    ratio = min(1.0, v * v * abs(curv) / a_lat_max)
    return math.sqrt(1.0 - ratio * ratio)


def _reachable(v_from, curv, a_long_max, a_lat_max, ds):
    """
    Vitesse atteignable après ds en partant de v_from, en respectant le cercle d'adhérence.

    L'adhérence latérale est évaluée à la plus grande des deux vitesses (celle de départ ou
    d'arrivée) : quelques itérations, en gardant la valeur la plus prudente.
    """
    best = v_to = v_from
    for k in range(3):
        ax = a_long_max * _grip_left(max(v_from, v_to), curv, a_lat_max)
        v_to = math.sqrt(v_from * v_from + 2.0 * ax * ds)
        best = v_to if k == 0 else min(best, v_to)
    return best


def _circular_smooth(values, half):
    """Moyenne glissante sur une boucle fermée (2 * half + 1 points)."""
    if half < 1:
        return values
    k = np.ones(2 * half + 1) / (2 * half + 1)
    padded = np.concatenate((values[-half:], values, values[:half]))
    return np.convolve(padded, k, mode='valid')


def depth_along(points, theta, vehicle, half_width):
    """
    Distance libre devant le pare-choc avant dans la direction theta.

    La bande a une largeur 2 * half_width et part de l'essieu avant, comme l'analyse des
    passages de geometry.py.
    """
    if points.shape[0] == 0:
        return float('inf')
    p = points - np.array([vehicle.wheelbase * 0.5, 0.0])
    c, s = math.cos(theta), math.sin(theta)
    u = c * p[:, 0] + s * p[:, 1]
    w = -s * p[:, 0] + c * p[:, 1]
    inside = (np.abs(w) < half_width) & (u > -0.05)
    if not inside.any():
        return float('inf')
    return float(u[inside].min()) - (vehicle.front_overhang - vehicle.wheelbase * 0.5)


class RaceLine:
    """Enregistre le tour 1, construit la trajectoire et calcule la commande de course."""

    def __init__(self, vehicle, nav_params, params, background=False):
        """
        background=True : la trajectoire est calculée dans un processus séparé à la fin du
        tour 1 (utilisé par local_navigator) : la commande continue pendant le calcul (un fil
        Python ne suffit pas, le calcul garderait le verrou global de Python).
        """
        self.veh, self.np, self.p = vehicle, nav_params, params
        self.background = background
        self.building = False  # calcul de la trajectoire en cours
        self._proc = None  # processus de calcul et sa liaison
        self._conn = None
        self.v_applied = None  # vitesse envoyée au cycle précédent (course ou réactif)
        self.opt_info = None
        self.samples = []  # poses (x, y) du tour en cours d'enregistrement
        self.walls = set()  # cases de 5 cm occupées, vues pendant le tour 1 (repère map)
        self.path = None  # (N, 2) trajectoire lissée et fermée
        self.speed = None  # (N,) profil de vitesse
        self.curv = None  # (N,) courbure
        self.laps = 0
        self.lap_times = []
        self.start = None
        self.lap_t0 = None
        self.last = None
        self.traveled = 0.0
        self.turned = 0.0
        self.idx = 0
        self.active = False  # dernière commande : course (True) ou réactive (False)
        self.status = 'tour 1'  # raison de la dernière décision (diagnostic, /race/status)
        self.corr = (0.0, 0.0, 0.0)  # pose map -> repère du tour 1 (tx, ty, angle)
        self.lookup = None  # grille du mur le plus proche (construite à la fin du tour 1)
        self.icp_ok = False

    @property
    def ready(self):
        return self.path is not None

    # ------------------------------------------------------------------ tours
    def update(self, pose, t, points=None):
        """
        Mettre à jour avec la pose SLAM et les points LiDAR (base_link), à chaque scan.

        Renvoie la durée du tour s'il vient de finir, sinon None.
        """
        self.poll()
        x, y, yaw = pose
        recording = self.path is None and not self.building
        if recording and points is not None and points.shape[0]:
            c, s = math.cos(yaw), math.sin(yaw)
            near = points[np.hypot(points[:, 0], points[:, 1]) < 2.0]  # murs proches, plus précis
            wx = x + c * near[:, 0] - s * near[:, 1]
            wy = y + s * near[:, 0] + c * near[:, 1]
            cells = zip(np.floor(wx / 0.05).astype(int), np.floor(wy / 0.05).astype(int))
            self.walls.update(cells)
        if self.start is None:
            self.start, self.lap_t0, self.last = (x, y, yaw), t, (x, y, yaw)
            self.samples = [(x, y)]
            return None
        d = math.hypot(x - self.last[0], y - self.last[1])
        if d < 1.0:  # un saut plus grand = correction du SLAM, pas un déplacement
            self.traveled += d
        self.turned += _wrap(yaw - self.last[2])
        self.last = (x, y, yaw)
        if recording and d > 0.01:
            self.samples.append((x, y))
        back = math.hypot(x - self.start[0], y - self.start[1]) < self.p.close_radius
        if self.traveled > self.p.min_lap_length and back and abs(self.turned) > 1.5 * math.pi:
            lap_time = t - self.lap_t0
            self.laps += 1
            self.lap_times.append(lap_time)
            self.lap_t0, self.traveled, self.turned = t, 0.0, 0.0
            if recording:
                self.start_build()
            return lap_time
        return None

    def build(self, pts, walls=None):
        """
        Construire la trajectoire et son profil de vitesse à partir du tour 1.

        pts : poses (x, y) du tour 1 ; walls : cases de murs vues au tour 1 (self.walls par
        défaut). Peut tourner dans un fil séparé (background=True) : la trajectoire n'est
        publiée (self.path) qu'une fois entièrement calculée.
        """
        p = self.p
        ref, _ = resample_closed(np.asarray(pts, dtype=float), p.spacing)
        half = int(p.smooth_window / p.spacing / 2)
        for _ in range(2):
            ref = np.column_stack((_circular_smooth(ref[:, 0], half),
                                   _circular_smooth(ref[:, 1], half)))
        self._build_wall_lookup(walls)
        path, self.opt_info = None, None
        if self.lookup is not None and p.optimize:  # trajectoire optimisée (raceline_opt.py)
            path, ds, self.opt_info = optimize_raceline(
                ref, self._wall_distance, p.wall_clearance,
                lambda q, d: float(np.sum(d / self._profile(q, d)[1])),
                self.veh.max_curvature, p.spacing, p.opt_spacing, p.opt_max_shift,
                tuple(p.opt_mus), p.opt_outer, p.opt_iterations)
        if path is None:  # ancienne méthode, ou aucune trajectoire optimisée acceptable
            path, ds = self._pushed_from_walls(ref, half)
        curv, v = self._profile(path, ds)
        self.ds, self.curv, self.speed = ds, curv, v
        self.path = path  # en dernier : la trajectoire devient utilisable

    def start_build(self):
        """Lancer le calcul de la trajectoire à partir du tour 1 enregistré."""
        pts = np.array(self.samples)
        if not self.background:
            self.build(pts)
            return
        self.building = True
        walls = np.array(list(self.walls), dtype=int).reshape(-1, 2)
        # 'spawn' : nouveau processus Python propre (un fork d'un nœud ROS, qui a ses propres
        # fils, n'est pas sûr)
        ctx = multiprocessing.get_context('spawn')
        self._conn, child_end = ctx.Pipe(duplex=False)
        self._proc = ctx.Process(target=_compute_raceline, daemon=True,
                                 args=(child_end, self.veh, self.np, self.p, pts, walls))
        self._proc.start()
        child_end.close()

    def poll(self):
        """Installer la trajectoire calculée en arrière-plan si elle est prête (sans attendre)."""
        if self._conn is None:
            return
        if self._conn.poll():
            try:
                result = self._conn.recv()
            except EOFError:
                result = ('erreur', 'processus interrompu')
        elif not self._proc.is_alive():
            result = ('erreur', f'processus arrêté (code {self._proc.exitcode})')
        else:
            return  # calcul en cours
        self._conn.close()
        self._proc.join(timeout=0.0)
        self._conn = self._proc = None
        try:
            if result[0] != 'ok':
                raise RuntimeError(result[1])
            path, ds, curv, speed, opt_info, lookup, lookup_lo = result[1:]
            self.lookup, self.lookup_lo = lookup, lookup_lo
            self.opt_info, self.ds, self.curv, self.speed = opt_info, ds, curv, speed
            self.path = path
        except Exception as e:  # le calcul a échoué : ancienne méthode, sur place (rapide)
            self.status = f'optimisation impossible ({e}) : chemin du tour 1 lissé'
            optimize, self.p.optimize = self.p.optimize, False
            try:
                self.build(np.array(self.samples))
            finally:
                self.p.optimize = optimize
        finally:
            self.building = False

    def _pushed_from_walls(self, ref, half):
        """Ancienne méthode : chemin du tour 1 lissé, écarté des murs puis relissé."""
        p = self.p
        path, ds = resample_closed(ref, p.spacing)
        x, y = path[:, 0], path[:, 1]
        if self.lookup is not None:
            for _ in range(15):
                path = np.column_stack((x, y))
                wall = self.nearest_walls(path)
                d = np.hypot(*(path - wall).T)  # inf si aucun mur proche
                push = np.clip(p.wall_clearance - d, 0.0, None) * 0.5
                away = np.where(np.isfinite(d)[:, None], (path - wall), 0.0) / np.where(
                    np.isfinite(d), np.maximum(d, 1e-6), 1.0)[:, None]
                x, y = x + push * away[:, 0], y + push * away[:, 1]
                light = max(1, half // 3)
                x, y = _circular_smooth(x, light), _circular_smooth(y, light)
        return np.column_stack((x, y)), ds

    def _profile(self, path, ds):
        """Courbure et profil de vitesse (cercle d'adhérence, freinage anticipé) d'un chemin."""
        p = self.p
        n = len(path)
        half = int(p.smooth_window / p.spacing / 2)
        curv = _circular_smooth(curvature_closed(path, ds), max(1, half // 2))
        v = np.minimum(p.v_max, np.sqrt(p.a_lat_max / np.maximum(np.abs(curv), 1e-6)))
        for _ in range(2):  # boucle fermée : deux passages suffisent pour propager
            for i in range(n - 1, -1, -1):  # freinage avant les virages
                v[i] = min(v[i], _reachable(v[(i + 1) % n], curv[i], p.d_max, p.a_lat_max, ds))
            for i in range(n):  # accélération en sortie de virage
                v[i] = min(v[i], _reachable(v[i - 1], curv[i - 1], p.a_max, p.a_lat_max, ds))
        return curv, v

    def _wall_distance(self, xy):
        """Distance au mur du tour 1 le plus proche (inf au-delà de la portée de la grille)."""
        return np.hypot(*(xy - self.nearest_walls(xy)).T)

    def _build_wall_lookup(self, walls=None, reach=8):
        """Construire la grille 5 cm du mur du tour 1 le plus proche (jusqu'à reach cases)."""
        walls = self.walls if walls is None else walls
        self.lookup = None
        if not walls:
            return
        cells = np.array(list(walls))
        lo = cells.min(axis=0) - reach - 1
        shape = tuple(cells.max(axis=0) - lo + reach + 2)
        near = np.full(shape + (2,), np.inf)
        near[cells[:, 0] - lo[0], cells[:, 1] - lo[1]] = (cells + 0.5) * 0.05
        centers = (np.stack(np.meshgrid(np.arange(shape[0]), np.arange(shape[1]), indexing='ij'),
                            axis=-1) + lo + 0.5) * 0.05
        for _ in range(reach):  # propagation du mur le plus proche vers les cases voisines
            best = near.copy()
            best_d = ((best - centers) ** 2).sum(axis=-1)
            for sx, sy in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)):
                cand = np.roll(near, (sx, sy), axis=(0, 1))
                d = ((cand - centers) ** 2).sum(axis=-1)
                better = d < best_d
                best[better], best_d[better] = cand[better], d[better]
            near = best
        self.lookup, self.lookup_lo = near, lo

    def nearest_walls(self, world):
        """Mur du tour 1 le plus proche de chaque point (inf si aucun à moins de 8 cases)."""
        idx = np.floor(world / 0.05).astype(int) - self.lookup_lo
        inside = ((idx >= 0) & (idx < self.lookup.shape[:2])).all(axis=1)
        q = np.full(world.shape, np.inf)
        q[inside] = self.lookup[idx[inside, 0], idx[inside, 1]]
        return q

    def localize(self, pose, points):
        """Recaler la pose (repère map) sur les murs du tour 1 ; renvoie la pose corrigée."""
        def apply(t, p):
            c, s = math.cos(t[2]), math.sin(t[2])
            return (t[0] + c * p[0] - s * p[1], t[1] + s * p[0] + c * p[1], p[2] + t[2])

        guess = apply(self.corr, pose)
        self.icp_ok = False
        if self.lookup is None or self.p.icp_iterations <= 0 or points.shape[0] == 0:
            return guess
        pts = points[np.hypot(points[:, 0], points[:, 1]) < 2.5]
        c, s = math.cos(guess[2]), math.sin(guess[2])
        world = np.column_stack((guess[0] + c * pts[:, 0] - s * pts[:, 1],
                                 guess[1] + s * pts[:, 0] + c * pts[:, 1]))
        total = np.eye(3)
        for _ in range(self.p.icp_iterations):
            q = self.nearest_walls(world)
            d = np.hypot(*(q - world).T)
            ok = np.isfinite(d) & (d < self.p.icp_max_dist)
            if ok.sum() < self.p.icp_min_points:
                return guess
            a, b = world[ok], q[ok]
            ca, cb = a.mean(axis=0), b.mean(axis=0)
            u, _, vt = np.linalg.svd((a - ca).T @ (b - cb))
            r = vt.T @ u.T
            if np.linalg.det(r) < 0:
                return guess
            t = cb - r @ ca
            world = world @ r.T + t
            step = np.eye(3)
            step[:2, :2], step[:2, 2] = r, t
            total = step @ total
        tx, ty = total[0, 2], total[1, 2]
        th = math.atan2(total[1, 0], total[0, 0])
        k = min(1.0, self.p.icp_max_step / max(math.hypot(tx, ty), 1e-9))  # pas de saut
        tx, ty, th = tx * k, ty * k, th * k
        # nouvelle correction = (pas ICP) o (correction précédente)
        c2, s2 = math.cos(th), math.sin(th)
        cx, cy, ct = self.corr
        self.corr = (tx + c2 * cx - s2 * cy, ty + s2 * cx + c2 * cy, ct + th)
        self.icp_ok = True
        return apply(self.corr, pose)

    # ------------------------------------------------------------------ commande
    def nearest(self, x, y):
        """Renvoyer l'indice du point de trajectoire le plus proche et la distance."""
        n = len(self.path)
        window = (self.idx + np.arange(-20, 80)) % n  # recherche locale, vers l'avant
        d2 = ((self.path[window] - (x, y)) ** 2).sum(axis=1)
        k = int(window[np.argmin(d2)])
        if d2.min() > self.p.max_offset ** 2:  # perdu : recherche sur tout le tour
            d2 = ((self.path - (x, y)) ** 2).sum(axis=1)
            k = int(np.argmin(d2))
        return k, math.sqrt(float(((self.path[k] - (x, y)) ** 2).sum()))

    def path_clearance(self, points, pose, k, horizon):
        """
        Mesurer l'espace libre le long des `horizon` prochains mètres de trajectoire.

        Pour chaque point de trajectoire : distance au point LiDAR le plus proche, moins la
        demi-largeur de la voiture (repère map).
        """
        n_ahead = int(horizon / self.ds) + 1
        if points.shape[0] == 0:
            return np.full(n_ahead, np.inf)
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        world = np.column_stack((x + c * points[:, 0] - s * points[:, 1],
                                 y + s * points[:, 0] + c * points[:, 1]))
        ahead = self.path[(k + np.arange(n_ahead)) % len(self.path)]
        d2 = ((ahead[:, None, :] - world[None, :, :]) ** 2).sum(axis=2)
        return np.sqrt(d2.min(axis=1)) - self.veh.width / 2

    def command(self, pose, points, out, v_now, dt):
        """Renvoyer la commande de course, ou None si le réactif doit garder la main."""
        if not self.ready:
            self.status = 'tour 1'
            return None
        if out.state != 'DRIVE':
            self.status = 'réactif : ' + out.state
            return None
        x, y, yaw = pose
        k, offset = self.nearest(x, y)
        if offset > self.p.max_offset:
            self.status = f'réactif : écart {offset:.2f} m'
            return None
        self.idx = k
        ld = self.p.lookahead_min + self.p.lookahead_gain * abs(v_now)
        j = (k + max(1, int(round(ld / self.ds)))) % len(self.path)
        dx, dy = self.path[j, 0] - x, self.path[j, 1] - y
        tx = math.cos(yaw) * dx + math.sin(yaw) * dy
        ty = -math.sin(yaw) * dx + math.cos(yaw) * dy
        alpha = math.atan2(ty, tx)
        if not any(q.lo - 0.05 <= alpha <= q.hi + 0.05 for q in out.passages):
            self.status = 'réactif : hors passage'  # trajectoire hors des passages libres
            return None
        if out.info.get('front_clear', 10.0) < self.np.stop_distance:
            self.status = 'réactif : obstacle devant'
            return None
        horizon = max(self.p.block_horizon, self.p.side_horizon)
        clear = self.path_clearance(points, pose, k, horizon)
        if clear[:int(self.p.block_horizon / self.ds) + 1].min() < self.p.block_clearance:
            self.status = 'réactif : trajectoire bloquée'  # le réactif contourne l'obstacle
            return None
        kappa = clamp(2.0 * math.sin(alpha) / ld, -self.veh.max_curvature, self.veh.max_curvature)
        v_target = min(self.speed[k], self.speed[(k + 4) % len(self.speed)])
        half_w = self.veh.width / 2 + self.np.safety_margin
        free = depth_along(points, alpha, self.veh, half_w)
        v_stop = math.sqrt(2.0 * self.np.d_max * max(0.0, free - self.p.stop_margin))
        # Passage étroit : mesuré le long de la trajectoire (l'indicateur du mode réactif se
        # déclenche aussi dans les virages à angle droit, où le mur d'en face réduit la largeur)
        if clear[:int(self.p.side_horizon / self.ds) + 1].min() < (
            self.np.safety_margin + self.p.side_margin
        ):
            v_target = min(v_target, self.np.v_narrow)
            self.status = 'course : étroit'
        else:
            self.status = 'course'
        v = clamp(v_target, v_now - self.np.d_max * dt, v_now + self.p.a_max * dt)
        v = max(0.0, min(v, v_stop))
        info = dict(out.info, race_index=k, race_offset=offset, race_v_profile=float(v_target))
        return replace(out, v=v, omega=v * kappa, theta=alpha, state=RACE, info=info)


def _compute_raceline(conn, vehicle, nav_params, params, pts, walls):
    """Calcul de la trajectoire dans le processus séparé (voir RaceLine.start_build)."""
    try:
        race = RaceLine(vehicle, nav_params, params)
        race.build(pts, set(map(tuple, walls.tolist())))
        conn.send(('ok', race.path, race.ds, race.curv, race.speed, race.opt_info,
                   race.lookup, getattr(race, 'lookup_lo', None)))
    except Exception as e:
        conn.send(('erreur', repr(e)))
    finally:
        conn.close()


def race_step(race, nav, out, points, pose, frame_is_map, dt, t):
    """Choisir entre navigation réactive et course ; renvoie (sortie appliquée, durée de tour)."""
    lap_time = None
    cmd = None
    # Vitesse réellement envoyée au cycle précédent. nav.step() a déjà été appelé pour ce
    # cycle et a modifié nav.ctrl.v avec sa propre cible (plus prudente) : partir de
    # nav.ctrl.v faisait plafonner la vitesse de course bien en dessous du profil.
    v_now = nav.ctrl.v if race.v_applied is None else race.v_applied
    if frame_is_map and pose is not None:
        lap_time = race.update(pose, t, points)
        if race.ready:
            cmd = race.command(race.localize(pose, points), points, out, v_now, dt)
        else:
            cmd = race.command(pose, points, out, v_now, dt)
    else:
        race.status = 'réactif : pas de pose SLAM'
    race.active = cmd is not None
    if cmd is None:
        race.v_applied = out.v
        return out, lap_time
    # le réactif repart de l'état réel s'il reprend la main
    nav.ctrl.v, nav.theta = cmd.v, cmd.theta
    race.v_applied = cmd.v
    return cmd, lap_time


__all__ = ['RaceParams', 'RaceLine', 'race_step', 'depth_along', 'RACE']
