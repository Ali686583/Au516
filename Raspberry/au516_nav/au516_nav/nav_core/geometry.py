"""Analyse géométrique du scan LiDAR 2D (sans dépendance ROS).

Idée centrale : pour chaque direction candidate φ, on "balaye" une BANDE de largeur
W = largeur robot + 2 x marge le long de φ. La profondeur libre d(φ) est la distance
jusqu'au premier point LiDAR qui tombe dans cette bande. Une ouverture plus étroite
que W n'est donc jamais vue comme libre : c'est le test de traversabilité réelle.
"""

import math
import numpy as np
from .scan_quality import ScanObservation, ObservedPoints


def scan_to_points(ranges, angle_min, angle_increment, range_min, range_max, vehicle, observed=False, inf_is_free=True):
    """LaserScan -> points (N, 2) exprimés dans base_link."""
    r = np.asarray(ranges, dtype=float)
    a = angle_min + angle_increment * np.arange(r.size)
    ok = np.isfinite(r) & (r >= max(range_min, 0.05)) & (r <= range_max)
    r, a = r[ok], a[ok] + vehicle.laser_yaw
    pts = np.column_stack((r * np.cos(a) + vehicle.laser_x, r * np.sin(a) + vehicle.laser_y))
    # On retire les points qui tombent sur la carrosserie (auto-occultation).
    body = (
        (pts[:, 0] > -vehicle.rear_overhang)
        & (pts[:, 0] < vehicle.front_overhang)
        & (np.abs(pts[:, 1]) < vehicle.width / 2)
    )
    pts = pts[~body]
    if observed:
        obs = ScanObservation(ranges, angle_min, angle_increment, range_min, range_max, vehicle, inf_is_free)
        return ObservedPoints(pts, obs)
    return pts


class StripAnalysis:
    """Résultat de l'analyse de toutes les directions pour un scan."""

    def __init__(self, headings, depth, left, right, left_min, right_min):
        self.headings = headings  # (H,) angles φ
        self.depth = depth  # (H,) profondeur libre d(φ)
        self.left = left  # (H,) distance robuste à la paroi gauche (médiane)
        self.right = right  # (H,) distance robuste à la paroi droite
        self.left_min = left_min  # (H,) distance mini à gauche (sécurité)
        self.right_min = right_min


def analyse_strips(points, vehicle, params):
    """Calcule d(φ) et les dégagements latéraux pour chaque direction candidate."""
    headings = np.arange(-params.heading_span, params.heading_span + 1e-9, params.heading_step)
    # Les arrondis YAML de span/step ne doivent pas supprimer la direction droite.
    mid = int(np.argmin(abs(headings)))
    if abs(headings[mid]) < params.heading_step / 2:
        headings[mid] = 0.0
    half_w = vehicle.width / 2 + params.safety_margin + params.extra_lateral_margin
    cap = params.lookahead_cap * 2
    H = headings.size
    observation = getattr(points, 'observation', None)
    if points.shape[0] == 0:
        inf = np.full(H, cap if observation is not None else 0.0)
        if observation is not None:
            inf = _observed_depth(headings, inf, vehicle, observation)
        return StripAnalysis(headings, inf, inf.copy(), inf.copy(), inf.copy(), inf.copy())

    # Les bandes partent du centre de l'essieu avant (là où la voiture "pivote" en pratique)
    origin = np.array([vehicle.wheelbase * 0.5, 0.0])
    p = points - origin
    c, s = np.cos(headings)[:, None], np.sin(headings)[:, None]
    u = c * p[:, 0] + s * p[:, 1]  # (H, N) avance le long de φ
    w = -s * p[:, 0] + c * p[:, 1]  # (H, N) écart latéral (gauche > 0)

    inside = (np.abs(w) < half_w) & (u > -0.05)
    depth = np.where(inside, u, np.inf).min(axis=1)
    depth = np.minimum(depth, cap)
    if observation is not None:
        depth = _observed_depth(headings, depth, vehicle, observation)

    lo, hi = params.side_window
    win = (u > lo) & (u < hi)
    left_mask = win & (w > 0)
    right_mask = win & (w < 0)
    left = _masked_percentile(np.where(left_mask, w, np.nan), 30, cap)
    right = _masked_percentile(np.where(right_mask, -w, np.nan), 30, cap)
    left_min = np.where(left_mask, w, np.inf).min(axis=1)
    right_min = np.where(right_mask, -w, np.inf).min(axis=1)
    return StripAnalysis(
        headings,
        depth,
        np.minimum(left, cap),
        np.minimum(right, cap),
        np.minimum(left_min, cap),
        np.minimum(right_min, cap),
    )


def _masked_percentile(arr, q, default):
    """Percentile ligne par ligne en ignorant les NaN (valeur par défaut si ligne vide)."""
    out = np.full(arr.shape[0], float(default))
    valid = ~np.isnan(arr)
    for i in np.nonzero(valid.any(axis=1))[0]:
        out[i] = np.percentile(arr[i, valid[i]], q)
    return out


def min_distance_in_cone(points, direction, half_angle, max_range=10.0):
    """Distance minimale des points situés dans un cône (pour la sécurité)."""
    if points.shape[0] == 0:
        return max_range
    ang = np.arctan2(points[:, 1], points[:, 0])
    d = np.hypot(points[:, 0], points[:, 1])
    diff = np.abs((ang - direction + math.pi) % (2 * math.pi) - math.pi)
    sel = diff < half_angle
    return float(d[sel].min()) if sel.any() else max_range


def _observed_depth(headings, depths, vehicle, observation):
    distances = np.arange(0.05, float(max(depths)) + 0.051, 0.05)
    if not len(distances):
        return np.zeros_like(depths)
    xy = np.stack((vehicle.wheelbase * 0.5 + np.cos(headings)[:, None] * distances,
                   np.sin(headings)[:, None] * distances), axis=-1)
    body = ((xy[..., 0] >= -vehicle.rear_overhang) & (xy[..., 0] <= vehicle.front_overhang)
            & (abs(xy[..., 1]) <= vehicle.width / 2))
    known = observation.observed(xy.reshape(-1, 2)).reshape(body.shape) | body
    first = np.where((~known).any(axis=1), distances[np.argmax(~known, axis=1)] - 0.05, distances[-1])
    return np.minimum(depths, np.maximum(first, 0.0))


def rear_clearance(points, vehicle):
    """Espace libre derrière le pare-choc arrière, dans la largeur du robot."""
    half = vehicle.width / 2 + 0.03
    behind = points[(points[:, 0] < -vehicle.rear_overhang) & (np.abs(points[:, 1]) < half)]
    if behind.shape[0] == 0:
        return _empty_clearance(points, vehicle, reverse=True)
    return float(-behind[:, 0].max() - vehicle.rear_overhang)


def front_clearance(points, vehicle, params):
    """Espace libre devant le pare-choc avant, dans la largeur du robot."""
    half = vehicle.width / 2 + params.safety_margin * 0.5
    ahead = points[(points[:, 0] > vehicle.front_overhang) & (np.abs(points[:, 1]) < half)]
    if ahead.shape[0] == 0:
        return _empty_clearance(points, vehicle)
    return float(ahead[:, 0].min() - vehicle.front_overhang)


def _empty_clearance(points, vehicle, reverse=False):
    obs = getattr(points, 'observation', None)
    if obs is None:
        return 10.0 if len(points) else 0.0  # legacy point clouds: obstacle evidence only
    distances = np.arange(0.03, 10.01, 0.03)
    x = -vehicle.rear_overhang - distances if reverse else vehicle.front_overhang + distances
    xy = np.array([(a, b) for a in x for b in (-vehicle.width / 2, 0.0, vehicle.width / 2)])
    known = obs.observed(xy).reshape(-1, 3).all(axis=1)
    bad = np.nonzero(~known)[0]
    return float(10.0 if not len(bad) else max(0.0, bad[0] * 0.03))


def arc_margin(points, vehicle, horizon, margin):
    """Marge effective historique et point qui la limite (pas l'obstacle d'arrêt)."""
    reach = horizon + vehicle.front_overhang + vehicle.width + margin
    pts = points[np.hypot(points[:, 0], points[:, 1]) < reach]
    if not len(pts):
        return margin, None
    gaps = np.maximum.reduce([pts[:, 0] - vehicle.front_overhang,
                              -vehicle.rear_overhang - pts[:, 0],
                              abs(pts[:, 1]) - vehicle.width / 2])
    index = int(np.argmin(gaps))
    return min(margin, max(0.0, float(gaps[index]) - .005)), [float(x) for x in pts[index]]


def arc_free(points, vehicle, kappa, horizon, margin, reverse=False, ds=0.03,
             rear_observation=None, *, extra_lateral_margin=0.0):
    """Distance (m, ≤ horizon) que l'essieu arrière peut parcourir sur l'arc de courbure `kappa`
    avant que l'empreinte de la voiture, élargie de `margin`, ne touche un point du scan.

    L’ajustement latéral s’applique à la marge nominale, même en couloir étroit.

    Repère base_link (essieu arrière, x devant). `reverse` : marche arrière sur le même arc.
    """
    lateral_margin = margin + extra_lateral_margin
    obs = getattr(points, 'observation', None)
    if reverse and obs is not None and rear_observation is not None:
        obs = rear_observation
    elif not reverse:
        obs = getattr(points, 'forward_observation', None) or obs
    if obs is not None:
        # Vérifier le périmètre balayé, y compris les coins ; une zone masquée
        # n'est pas libérée par l'absence de points. Pas d'extrapolation derrière un impact.
        hw = vehicle.width / 2 + lateral_margin
        ux = np.linspace(-vehicle.rear_overhang - margin, vehicle.front_overhang + margin,
                         math.ceil((vehicle.length + 2 * margin) / ds) + 1)
        uy = np.linspace(-hw, hw, math.ceil(2 * hw / ds) + 1)
        boundary = np.array([(x, y) for x in ux for y in (-hw, hw)]
                            + [(x, y) for x in (-vehicle.rear_overhang - margin, vehicle.front_overhang + margin) for y in uy])
        travel = np.arange(ds, horizon + ds / 2, ds)
        signed = -travel if reverse else travel
        yaw = kappa * signed
        x = signed if abs(kappa) < 1e-6 else np.sin(yaw) / kappa
        y = np.zeros_like(signed) if abs(kappa) < 1e-6 else (1 - np.cos(yaw)) / kappa
        px = x[:, None] + np.cos(yaw)[:, None] * boundary[:, 0] - np.sin(yaw)[:, None] * boundary[:, 1]
        py = y[:, None] + np.sin(yaw)[:, None] * boundary[:, 0] + np.cos(yaw)[:, None] * boundary[:, 1]
        eps = 1e-9  # direction quasi droite : éviter une fausse sortie numérique de l'empreinte
        body = (px >= -vehicle.rear_overhang - margin - eps) & (px <= vehicle.front_overhang + margin + eps) & (abs(py) <= hw + eps)
        known = obs.observed(np.column_stack((px.ravel(), py.ravel()))).reshape(px.shape) | body
        bad = np.nonzero(~known.all(axis=1))[0]
        if len(bad):
            horizon = min(horizon, float(bad[0] * ds))
    if points.shape[0] == 0:
        return horizon if obs is not None else 0.0
    reach = horizon + vehicle.front_overhang + vehicle.width + max(margin, lateral_margin)
    pts = points[np.hypot(points[:, 0], points[:, 1]) < reach]
    if pts.shape[0] == 0:
        return horizon
    # Mur déjà dans la marge (couloir étroit) : la marge se réduit à l'écart actuel, sinon
    # tous les arcs seraient bloqués et la voiture ne pourrait même plus s'écarter du mur.
    margin, _ = arc_margin(pts, vehicle, horizon, margin)
    if extra_lateral_margin == 0.0:
        lateral_margin = margin
    s = np.arange(ds, horizon + 1e-9, ds) * (-1.0 if reverse else 1.0)
    if abs(kappa) < 1e-6:
        x, y, yaw = s, np.zeros_like(s), np.zeros_like(s)
    else:
        yaw = kappa * s
        x, y = np.sin(yaw) / kappa, (1.0 - np.cos(yaw)) / kappa
    c, sn = np.cos(yaw)[:, None], np.sin(yaw)[:, None]
    dx, dy = pts[None, :, 0] - x[:, None], pts[None, :, 1] - y[:, None]
    u, v = c * dx + sn * dy, -sn * dx + c * dy
    inside = (
        (u > -vehicle.rear_overhang - margin)
        & (u < vehicle.front_overhang + margin)
        & (np.abs(v) < vehicle.width / 2 + lateral_margin)
    ).any(axis=1)
    hit = np.nonzero(inside)[0]
    return float(horizon if hit.size == 0 else hit[0] * ds)
