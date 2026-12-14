"""
Trajectoire de course optimisée, calculée après le tour 1 (sans dépendance ROS).

Méthode (inspirée de Braghin et al. 2008 et Heilmeier et al. 2020, "minimum curvature") :
  * on part d'une ligne de référence fermée (le chemin du tour 1, rééchantillonné et lissé) ;
  * chaque point peut glisser le long de sa normale : p_i = ref_i + alpha_i * n_i ;
  * alpha_i est borné pour que la trajectoire reste à au moins `clearance` de tout mur vu au
    tour 1 (distance euclidienne au mur le plus proche, pas seulement le long de la normale) ;
  * on minimise   sum |D² p|²  +  mu * ds² * sum |D p|²
      - le premier terme approche la somme des courbures au carré (virages plus ouverts),
      - le second la longueur du chemin (corde des virages, trajectoire plus courte) ;
    les deux sont quadratiques en alpha : problème quadratique avec bornes, résolu par gradient
    projeté accéléré (FISTA), en numpy seul (pas de scipy nécessaire sur le Pi) ;
  * mu est choisi parmi quelques valeurs : on garde la trajectoire dont le temps au tour
    théorique (profil de vitesse fourni par l'appelant) est le plus court. Sur la voiture
    AU516, la vitesse est surtout limitée par le moteur (environ 0,8 m/s) : une trajectoire
    purement à courbure minimale élargit les virages et rallonge le tour, d'où ce compromis ;
  * comme Heilmeier, on répète : la ligne obtenue est rééchantillonnée, les normales et les
    bornes sont recalculées, et on optimise de nouveau.

Entrées indépendantes de la façon dont le tour 1 est fait : un chemin fermé (N, 2) et une
fonction qui donne la distance au mur le plus proche d'un point (repère map).
"""

import numpy as np


def resample_closed(path, spacing):
    """Rééchantillonner un chemin fermé (N, 2) à pas régulier ; renvoie (points, pas réel)."""
    closed = np.vstack((path, path[:1]))
    s = np.concatenate(([0.0], np.cumsum(np.hypot(*np.diff(closed, axis=0).T))))
    n = max(16, int(round(s[-1] / spacing)))
    s_new = np.linspace(0.0, s[-1], n, endpoint=False)
    pts = np.column_stack((np.interp(s_new, s, closed[:, 0]), np.interp(s_new, s, closed[:, 1])))
    return pts, s[-1] / n


def normals_closed(path):
    """Normales unitaires (vers la gauche du sens de marche) d'un chemin fermé."""
    t = np.roll(path, -1, axis=0) - np.roll(path, 1, axis=0)
    t /= np.maximum(np.hypot(t[:, 0], t[:, 1]), 1e-9)[:, None]
    return np.column_stack((-t[:, 1], t[:, 0]))


def curvature_closed(path, ds):
    """Courbure signée d'un chemin fermé régulièrement échantillonné."""
    dx = (np.roll(path[:, 0], -1) - np.roll(path[:, 0], 1)) / (2 * ds)
    dy = (np.roll(path[:, 1], -1) - np.roll(path[:, 1], 1)) / (2 * ds)
    ddx = (np.roll(path[:, 0], -1) - 2 * path[:, 0] + np.roll(path[:, 0], 1)) / ds ** 2
    ddy = (np.roll(path[:, 1], -1) - 2 * path[:, 1] + np.roll(path[:, 1], 1)) / ds ** 2
    return (dx * ddy - dy * ddx) / np.maximum((dx ** 2 + dy ** 2) ** 1.5, 1e-9)


def offset_bounds(path, normals, wall_distance, clearance, max_shift, step=0.025):
    """
    Bornes [lo, hi] du décalage de chaque point le long de sa normale.

    On teste les décalages de -max_shift à +max_shift ; un décalage est permis si le point
    décalé est à au moins `clearance` du mur le plus proche. On garde l'intervalle permis qui
    contient (ou est le plus proche de) 0. Si aucun décalage n'est permis, on fixe le point là
    où il est le plus loin des murs. Renvoie (lo, hi, nombre de points sans décalage permis).
    """
    a = np.arange(-max_shift, max_shift + 1e-9, step)
    q = path[:, None, :] + a[None, :, None] * normals[:, None, :]
    dist = wall_distance(q.reshape(-1, 2)).reshape(len(path), len(a))
    ok = dist >= clearance
    lo, hi = np.empty(len(path)), np.empty(len(path))
    squeezed = 0
    for i in range(len(path)):
        good = np.nonzero(ok[i])[0]
        if good.size == 0:
            squeezed += 1
            lo[i] = hi[i] = a[int(np.argmax(dist[i]))]
            continue
        k = good[np.argmin(np.abs(a[good]))]
        j0 = k
        while j0 > 0 and ok[i, j0 - 1]:
            j0 -= 1
        j1 = k
        while j1 < len(a) - 1 and ok[i, j1 + 1]:
            j1 += 1
        lo[i], hi[i] = a[j0], a[j1]
    return lo, hi, squeezed


def _d1(p):
    return np.roll(p, -1, axis=0) - p


def _d2(p):
    return np.roll(p, -1, axis=0) - 2.0 * p + np.roll(p, 1, axis=0)


def solve_offsets(ref, normals, lo, hi, mu, ds, iterations):
    """
    Décalages alpha (N,) dans [lo, hi] qui minimisent |D²p|² + mu·ds²·|Dp|², p = ref + alpha·n.

    Gradient projeté accéléré (FISTA), O(N) par itération (décalages circulaires).
    Constante de Lipschitz du gradient <= 32 + 8·mu·ds².
    """
    w = mu * ds * ds
    step = 1.0 / (32.0 + 8.0 * w)
    a = np.clip(np.zeros(len(ref)), lo, hi)
    y, t = a.copy(), 1.0
    for _ in range(iterations):
        p = ref + y[:, None] * normals
        # gradient de |D²p|² : 2·D²(D²p) ; gradient de |Dp|² : -2·D²p
        g = 2.0 * _d2(_d2(p)) - 2.0 * w * _d2(p)
        grad = (g * normals).sum(axis=1)
        a_new = np.clip(y - step * grad, lo, hi)
        t_new = 0.5 * (1.0 + np.sqrt(1.0 + 4.0 * t * t))
        y = a_new + ((t - 1.0) / t_new) * (a_new - a)
        a, t = a_new, t_new
    return a


def _optimize_one(ref, wall_distance, clearance, spacing, max_shift, mu, outer, iterations):
    path, ds = resample_closed(ref, spacing)
    squeezed = 0
    for _ in range(outer):
        n = normals_closed(path)
        lo, hi, squeezed = offset_bounds(path, n, wall_distance, clearance, max_shift)
        alpha = solve_offsets(path, n, lo, hi, mu, ds, iterations)
        path, ds = resample_closed(path + alpha[:, None] * n, spacing)
    return path, ds, squeezed


def optimize_raceline(ref, wall_distance, clearance, lap_time, max_curvature,
                      spacing=0.05, opt_spacing=0.10, max_shift=0.8,
                      mus=(1.0, 4.0, 16.0, 64.0), outer=2, iterations=800):
    """
    Trajectoire optimisée autour de la ligne de référence fermée ref (N, 2).

    wall_distance(xy (M, 2)) -> (M,) distance au mur le plus proche (inf si aucun mur proche).
    clearance : distance minimale gardée entre la trajectoire et les murs (m).
    lap_time(path, ds) -> temps au tour théorique (s), pour choisir le compromis mu.
    max_curvature : courbure maximale que la voiture peut suivre ; une trajectoire qui la
                    dépasse est écartée.
    max_shift : écart maximal à la ligne de référence (on ne s'aventure pas loin du chemin
                réellement parcouru au tour 1, là où les murs n'ont peut-être pas été vus).
    L'optimisation se fait au pas opt_spacing (plus rapide), le résultat est rééchantillonné
    au pas spacing. Renvoie (trajectoire (M, 2), pas, info) ou (None, None, info) si aucune
    trajectoire n'est acceptable.
    """
    ref = np.asarray(ref, dtype=float)
    best, info = None, dict(candidates=[])
    for mu in mus:
        path, ds, squeezed = _optimize_one(ref, wall_distance, clearance, opt_spacing,
                                           max_shift, mu, outer, iterations)
        # courbure mesurée sur les points optimisés : après rééchantillonnage linéaire, chaque
        # ancien point devient un petit angle qui gonfle artificiellement la courbure
        kappa = np.abs(curvature_closed(path, ds)).max()
        path, ds = resample_closed(path, spacing)
        t = lap_time(path, ds)
        info['candidates'].append(dict(mu=mu, lap_time=t, max_curvature=kappa,
                                       squeezed=squeezed))
        if kappa <= max_curvature and (best is None or t < best[2]):
            best = (path, ds, t, mu)
    if best is None:
        return None, None, info
    info.update(mu=best[3], lap_time=best[2])
    return best[0], best[1], info


__all__ = ['optimize_raceline', 'resample_closed', 'normals_closed', 'offset_bounds',
           'solve_offsets', 'curvature_closed']
