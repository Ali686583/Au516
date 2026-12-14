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

Fermeture de la boucle du tour 1 : pendant le tour 1, la pose SLAM dérive (quelques degrés de
cap = plusieurs dizaines de cm à l'autre bout de la piste). slam_toolbox corrige SA carte quand il
ferme la boucle, mais les murs et le chemin enregistrés ici gardaient les poses non corrigées :
murs du tour 1 décalés, trajectoire qui « saute » au point de départ, recalage ICP perdu. À la fin
du tour 1, on fait donc notre propre fermeture de boucle (_correct_lap1) :
  * les sauts de la pose SLAM pendant le tour (fermeture de boucle de slam_toolbox, détectée en
    comparant avec l'odométrie) sont retirés, pour avoir un tour continu ;
  * les scans de la fin du tour sont recalés sur les murs vus au début (même endroit) : on obtient
    l'erreur accumulée sur le tour ;
  * cette erreur est répartie le long du tour (proportionnellement à la distance parcourue), puis
    murs et chemin sont reconstruits à partir des poses corrigées.

Recalage aux tours suivants : à chaque scan, le scan est recalé par ICP sur les murs du tour 1
(corrigés). La pose de départ du recalage vient de l'odométrie (repère odom) si elle est fournie :
elle dérive lentement et ne saute jamais, contrairement à la pose SLAM (qui saute à chaque
fermeture de boucle). Si le recalage est perdu (trop peu de points appariés), une recherche plus
large (_register) retrouve la pose.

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
    # Fermeture de la boucle du tour 1 (voir _correct_lap1)
    loop_closure: bool = True
    closure_max_shift: float = 0.8  # erreur de fin de tour cherchée jusqu'à ... (m)
    closure_max_angle: float = 0.26  # ... et jusqu'à ... (rad, 15°)
    slam_jump_dist: float = 0.10  # écart SLAM / odométrie en un scan au-delà duquel on
    slam_jump_angle: float = 0.05  # considère que le SLAM a sauté (m, rad)
    reloc_max_shift: float = 0.5  # recherche large quand le recalage ICP est perdu (m)
    reloc_max_angle: float = 0.17  # (rad, 10°)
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


def _se2(x, y, th):
    c, s = math.cos(th), math.sin(th)
    return np.array([[c, -s, x], [s, c, y], [0.0, 0.0, 1.0]])


def _se2_of(m):
    return float(m[0, 2]), float(m[1, 2]), math.atan2(m[1, 0], m[0, 0])


def _transform(m, pts):
    return pts @ m[:2, :2].T + m[:2, 2]


def _nearest_grid(cells, reach=8):
    """Grille 5 cm donnant, pour chaque case, le mur le plus proche (jusqu'à reach cases)."""
    cells = np.asarray(list(cells) if isinstance(cells, set) else cells, dtype=int)
    if cells.size == 0:
        return None, None
    cells = cells.reshape(-1, 2)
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
    return near, lo


def _nearest_query(near, lo, world):
    """Mur le plus proche de chaque point (inf hors de la grille ou trop loin)."""
    idx = np.floor(world / 0.05).astype(int) - lo
    inside = ((idx >= 0) & (idx < near.shape[:2])).all(axis=-1)
    q = np.full(world.shape, np.inf)
    q[inside] = near[idx[inside, 0], idx[inside, 1]]
    return q


def _cells(points):
    return set(zip(np.floor(points[:, 0] / 0.05).astype(int),
                   np.floor(points[:, 1] / 0.05).astype(int)))


def _icp(world, near, lo, iterations, max_dist, min_points):
    """ICP point à point sur la grille des murs ; renvoie la transformation (3x3) ou None."""
    total = np.eye(3)
    for _ in range(iterations):
        q = _nearest_query(near, lo, world)
        d = np.hypot(*(q - world).T)
        ok = np.isfinite(d) & (d < max_dist)
        if ok.sum() < min_points:
            return None
        a, b = world[ok], q[ok]
        ca, cb = a.mean(axis=0), b.mean(axis=0)
        u, _, vt = np.linalg.svd((a - ca).T @ (b - cb))
        r = vt.T @ u.T
        if np.linalg.det(r) < 0:
            return None
        step = np.eye(3)
        step[:2, :2], step[:2, 2] = r, cb - r @ ca
        world = _transform(step, world)
        total = step @ total
    return total


def _register(src, near, lo, center, max_shift, max_angle, inlier=0.06):
    """
    Recherche exhaustive de la transformation rigide qui pose les points src sur les murs.

    Rotation autour de center (|angle| <= max_angle) puis translation (<= max_shift), d'abord
    grossière puis fine autour du meilleur résultat. Score : nombre de points à moins de
    `inlier` d'un mur, à égalité on préfère la plus petite correction. Une correction n'est
    gardée que si elle pose nettement plus de points sur les murs qu'aucune correction (sinon,
    dans un couloir droit, la grille de 5 cm suffit à faire « trouver » une erreur fictive).
    Renvoie (3x3, part des points posés sur un mur).
    """
    if src.shape[0] == 0 or near is None:
        return np.eye(3), 0.0
    q = src - center
    n = src.shape[0]

    def search(t0, th0, t_span, t_step, a_span, a_step):
        ts = np.arange(-t_span, t_span + 1e-9, t_step)
        tx, ty = (g.ravel() for g in np.meshgrid(ts + t0[0], ts + t0[1], indexing='ij'))
        keep = np.hypot(tx, ty) <= max_shift + 1e-9
        tx, ty = tx[keep], ty[keep]
        best = (-np.inf, 0.0, 0.0, 0.0, 0)
        for th in np.arange(-a_span, a_span + 1e-9, a_step) + th0:
            if abs(th) > max_angle + 1e-9:
                continue
            c, s = math.cos(th), math.sin(th)
            r = q @ np.array([[c, s], [-s, c]]) + center
            p = r[None, :, :] + np.column_stack((tx, ty))[:, None, :]
            w = _nearest_query(near, lo, p.reshape(-1, 2)).reshape(p.shape)
            hits = (np.hypot(*(w - p).transpose(2, 0, 1)) < inlier).sum(axis=1)
            score = hits - 0.05 * n * (np.hypot(tx, ty) / max(max_shift, 1e-6)
                                       + abs(th) / max(max_angle, 1e-6))
            k = int(np.argmax(score))
            if score[k] > best[0]:
                best = (score[k], tx[k], ty[k], th, int(hits[k]))
        return best

    base = np.hypot(*(_nearest_query(near, lo, src) - src).T) < inlier
    base = int(base.sum())  # points déjà sur un mur sans correction
    _, bx, by, bth, _ = search((0.0, 0.0), 0.0, max_shift, 0.08, max_angle, math.radians(3.0))
    _, bx, by, bth, hits = search((bx, by), bth, 0.08, 0.02, math.radians(3.0),
                                  math.radians(0.75))
    if hits < base + max(5, 0.05 * n):
        return np.eye(3), base / n
    c, s = math.cos(bth), math.sin(bth)
    rot = np.array([[c, -s], [s, c]])
    m = np.eye(3)
    m[:2, :2], m[:2, 2] = rot, center - rot @ center + (bx, by)
    return m, hits / n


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
        self.walls = set()  # cases de murs ajoutées à celles du tour 1 (tests)
        # tour 1 enregistré scan par scan : pose SLAM, pose odométrie (ou None), distance
        # parcourue, points LiDAR proches (base_link)
        self.k_pose, self.k_odom, self.k_s, self.k_pts = [], [], [], []
        self.closure_info = None  # résultat de la fermeture de boucle du tour 1
        self.loc_src = 'map'  # repère de la pose de départ du recalage : 'map' ou 'odom'
        self.icp_fail = 0
        self.last_reloc = -1e9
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
    def update(self, pose, t, points=None, odom=None):
        """
        Mettre à jour avec la pose SLAM, les points LiDAR (base_link) et la pose odométrie
        (repère odom, facultative), à chaque scan.

        Renvoie la durée du tour s'il vient de finir, sinon None.
        """
        self.poll()
        x, y, yaw = pose
        recording = self.path is None and not self.building
        if self.start is None:
            self.start, self.lap_t0, self.last = (x, y, yaw), t, (x, y, yaw)
            self.samples = [(x, y)]
            if recording:
                self._record(pose, odom, points, 0.0)
            return None
        d = math.hypot(x - self.last[0], y - self.last[1])
        if d < 1.0:  # un saut plus grand = correction du SLAM, pas un déplacement
            self.traveled += d
        if recording:
            self._record(pose, odom, points, self.traveled)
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

    def _record(self, pose, odom, points, s):
        """Mémoriser un scan du tour 1 (murs proches, plus précis, un point sur deux)."""
        if points is None:
            near = np.zeros((0, 2), dtype=np.float32)
        else:
            near = points[np.hypot(points[:, 0], points[:, 1]) < 2.0][::2].astype(np.float32)
        self.k_pose.append(tuple(pose))
        self.k_odom.append(None if odom is None else tuple(odom))
        self.k_s.append(s)
        self.k_pts.append(near)

    def lap1_data(self):
        """Le tour 1 enregistré (envoyé au processus de calcul)."""
        has_odom = len(self.k_odom) > 0 and all(o is not None for o in self.k_odom)
        return dict(pose=np.array(self.k_pose, dtype=float).reshape(-1, 3),
                    odom=np.array(self.k_odom, dtype=float) if has_odom else None,
                    s=np.array(self.k_s, dtype=float), pts=list(self.k_pts))

    def _correct_lap1(self, lap):
        """
        Fermer la boucle du tour 1 ; renvoie les poses corrigées (K, 3) et un résumé.

        1) sauts du SLAM retirés (si l'odométrie est connue) ; 2) les scans de la fin du tour
        sont recalés sur les murs du début ; 3) l'erreur trouvée est répartie le long du tour.
        """
        p = self.p
        poses, odom, s, pts = lap['pose'].copy(), lap['odom'], lap['s'], lap['pts']
        info = dict(jumps=0, closure='non faite')
        k = len(poses)
        if k < 3:
            return poses, info
        if odom is not None:  # 1) on enchaîne les déplacements, ceux de l'odométrie aux sauts
            fixed = [_se2(*poses[0])]
            for i in range(1, k):
                d_slam = np.linalg.inv(_se2(*lap['pose'][i - 1])) @ _se2(*lap['pose'][i])
                d_odom = np.linalg.inv(_se2(*odom[i - 1])) @ _se2(*odom[i])
                ex, ey, eth = _se2_of(d_slam @ np.linalg.inv(d_odom))
                if math.hypot(ex, ey) > p.slam_jump_dist or abs(eth) > p.slam_jump_angle:
                    info['jumps'] += 1
                    d_slam = d_odom
                fixed.append(fixed[-1] @ d_slam)
            poses = np.array([_se2_of(m) for m in fixed])
        if not p.loop_closure:
            return poses, info
        total = s[-1]
        ref = [i for i in range(k) if s[i] < min(3.0, 0.3 * total)]
        qry = [i for i in range(k) if s[i] > total - 1.5]
        if not ref or not qry or ref[-1] >= qry[0]:
            return poses, info

        def world(ids):
            out = [_transform(_se2(*poses[i]), pts[i].astype(float)) for i in ids]
            return np.vstack(out) if out else np.zeros((0, 2))

        near, lo = _nearest_grid(_cells(world(ref)))
        center = poses[-1, :2].copy()
        # seulement les points proches de l'arrivée : ils restent dans la zone vue au début du
        # tour quelle que soit la correction essayée (sinon, dans un couloir droit, décaler le
        # long du couloir « recouvre » mieux les murs du début et la correction est fausse)
        src = world(qry)
        src = src[np.hypot(*(src - center).T) < 1.0]
        if near is None or src.shape[0] < 30:
            return poses, info
        src = src[np.linspace(0, src.shape[0] - 1, min(500, src.shape[0])).astype(int)]
        m, ratio = _register(src, near, lo, center, p.closure_max_shift, p.closure_max_angle)
        if np.allclose(m, np.eye(3)):
            info['closure'] = 'inutile (erreur non mesurable)'
            return poses, info
        refine = _icp(_transform(m, src), near, lo, 6, 0.10, 30)
        if refine is not None:
            m = refine @ m
        if ratio < 0.5:
            info['closure'] = f'refusée ({ratio:.0%} des points posés sur un mur)'
            return poses, info
        th = math.atan2(m[1, 0], m[0, 0])
        t = m[:2, 2] - center + m[:2, :2] @ center  # m = rotation autour de center, puis t
        info.update(closure='faite', shift=float(np.hypot(*t)), angle=math.degrees(th),
                    ratio=ratio)
        for i in range(k):  # 3) répartition le long du tour
            f = s[i] / total
            c, sn = math.cos(f * th), math.sin(f * th)
            dx, dy = poses[i, 0] - center[0], poses[i, 1] - center[1]
            poses[i] = (center[0] + c * dx - sn * dy + f * t[0],
                        center[1] + sn * dx + c * dy + f * t[1], poses[i, 2] + f * th)
        return poses, info

    def build_from_lap(self, lap):
        """Fermer la boucle du tour 1, reconstruire murs et chemin, puis la trajectoire."""
        poses, self.closure_info = self._correct_lap1(lap)
        walls = set(self.walls)
        for pose, pts in zip(poses, lap['pts']):
            if pts.shape[0]:
                walls |= _cells(_transform(_se2(*pose), pts.astype(float)))
        xy = poses[:, :2]
        keep = np.concatenate(([True], np.hypot(*np.diff(xy, axis=0).T) > 0.01))
        self.build(xy[keep], walls)
        self.end_pose = tuple(poses[-1])

    def init_localization(self, lap):
        """Recalage des tours suivants : repère de départ (odom si connue) et correction."""
        end = _se2(*self.end_pose)
        if lap['odom'] is not None:
            self.loc_src, src = 'odom', _se2(*lap['odom'][-1])
        else:
            self.loc_src, src = 'map', _se2(*lap['pose'][-1])
        self.corr = _se2_of(end @ np.linalg.inv(src))
        self.icp_fail = 0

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
        lap = self.lap1_data()
        self._lap = lap
        if not self.background:
            self.build_from_lap(lap)
            self.init_localization(lap)
            return
        self.building = True
        walls = np.array(list(self.walls), dtype=int).reshape(-1, 2)
        # 'spawn' : nouveau processus Python propre (un fork d'un nœud ROS, qui a ses propres
        # fils, n'est pas sûr)
        ctx = multiprocessing.get_context('spawn')
        self._conn, child_end = ctx.Pipe(duplex=False)
        self._proc = ctx.Process(target=_compute_raceline, daemon=True,
                                 args=(child_end, self.veh, self.np, self.p, lap, walls))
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
            (path, ds, curv, speed, opt_info, lookup, lookup_lo, self.closure_info,
             self.end_pose) = result[1:]
            self.lookup, self.lookup_lo = lookup, lookup_lo
            self.opt_info, self.ds, self.curv, self.speed = opt_info, ds, curv, speed
            self.init_localization(self._lap)
            self.path = path
        except Exception as e:  # le calcul a échoué : ancienne méthode, sur place (rapide)
            self.status = f'optimisation impossible ({e}) : chemin du tour 1 lissé'
            optimize, closure = self.p.optimize, self.p.loop_closure
            self.p.optimize = self.p.loop_closure = False
            try:
                self.build_from_lap(self._lap)
                self.init_localization(self._lap)
            finally:
                self.p.optimize, self.p.loop_closure = optimize, closure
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
        self.lookup, self.lookup_lo = _nearest_grid(walls, reach)

    def nearest_walls(self, world):
        """Mur du tour 1 le plus proche de chaque point (inf si aucun à moins de 8 cases)."""
        return _nearest_query(self.lookup, self.lookup_lo, world)

    def localize(self, pose, points, t=0.0):
        """
        Recaler la pose sur les murs du tour 1 ; renvoie la pose corrigée.

        pose : pose SLAM (repère map) ou odométrie (repère odom), selon self.loc_src.
        """
        def apply(c, p):
            return _se2_of(_se2(*c) @ _se2(*p))

        guess = apply(self.corr, pose)
        self.icp_ok = False
        if self.lookup is None or self.p.icp_iterations <= 0 or points.shape[0] == 0:
            return guess
        pts = points[np.hypot(points[:, 0], points[:, 1]) < 2.5]
        world = _transform(_se2(*guess), pts)
        total = _icp(world, self.lookup, self.lookup_lo, self.p.icp_iterations,
                     self.p.icp_max_dist, self.p.icp_min_points)
        if total is None:  # recalage perdu
            self.icp_fail += 1
            if self.icp_fail >= 3 and t - self.last_reloc > 1.0 and pts.shape[0] >= 30:
                self.last_reloc = t  # recherche large, au plus une fois par seconde
                sub = world[np.linspace(0, len(world) - 1, min(200, len(world))).astype(int)]
                m, ratio = _register(sub, self.lookup, self.lookup_lo, np.array(guess[:2]),
                                     self.p.reloc_max_shift, self.p.reloc_max_angle)
                if ratio > 0.6:  # pose retrouvée : on saute directement
                    self.corr = _se2_of(m @ _se2(*self.corr))
                    self.icp_fail = 0
                    return apply(self.corr, pose)
            return guess
        self.icp_fail = 0
        tx, ty, th = _se2_of(total)
        k = min(1.0, self.p.icp_max_step / max(math.hypot(tx, ty), 1e-9))  # pas de saut
        # nouvelle correction = (pas ICP) o (correction précédente)
        self.corr = _se2_of(_se2(tx * k, ty * k, th * k) @ _se2(*self.corr))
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


def _compute_raceline(conn, vehicle, nav_params, params, lap, walls):
    """Calcul de la trajectoire dans le processus séparé (voir RaceLine.start_build)."""
    try:
        race = RaceLine(vehicle, nav_params, params)
        race.walls = set(map(tuple, walls.tolist()))
        race.build_from_lap(lap)
        conn.send(('ok', race.path, race.ds, race.curv, race.speed, race.opt_info,
                   race.lookup, getattr(race, 'lookup_lo', None), race.closure_info,
                   race.end_pose))
    except Exception as e:
        conn.send(('erreur', repr(e)))
    finally:
        conn.close()


def race_step(race, nav, out, points, pose, frame_is_map, dt, t, odom=None):
    """
    Choisir entre navigation réactive et course ; renvoie (sortie appliquée, durée de tour).

    odom : pose dans le repère odom (facultative, recommandée) : sert à retirer les sauts du
    SLAM au tour 1 et de point de départ au recalage des tours suivants.
    """
    lap_time = None
    cmd = None
    # Vitesse réellement envoyée au cycle précédent. nav.step() a déjà été appelé pour ce
    # cycle et a modifié nav.ctrl.v avec sa propre cible (plus prudente) : partir de
    # nav.ctrl.v faisait plafonner la vitesse de course bien en dessous du profil.
    v_now = nav.ctrl.v if race.v_applied is None else race.v_applied
    if frame_is_map and pose is not None:
        lap_time = race.update(pose, t, points, odom)
        if race.ready and race.loc_src == 'odom' and odom is None:
            race.status = 'réactif : pas de pose odom'
        elif race.ready:
            src = odom if race.loc_src == 'odom' else pose
            cmd = race.command(race.localize(src, points, t), points, out, v_now, dt)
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
