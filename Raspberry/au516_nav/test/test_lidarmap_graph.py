"""Graphe de poses de la carte LiDAR : une boucle corrige une dérive de cap régulière."""
import math

import numpy as np

from au516_nav.nav_core.lidarmap import between, compose, optimize_graph


def test_boucle_corrige_derive_de_cap():
    n = 60
    T = [np.array([2 * math.cos(2 * math.pi * i / n), 2 * math.sin(2 * math.pi * i / n),
                   2 * math.pi * i / n + math.pi / 2]) for i in range(n)]
    rel = [between(T[i], T[i + 1]) for i in range(n - 1)]
    X = [T[0]]
    for r in rel:  # front-end qui dérive de 0,5° par keyframe (30° par tour)
        X.append(compose(X[-1], r + np.array([0.0, 0.0, math.radians(0.5)])))
    X = np.array(X)
    I = list(range(n - 1)) + [n - 1]
    J = list(range(1, n)) + [0]
    Z = np.array([compose(r, np.array([0.0, 0.0, math.radians(0.5)])) for r in rel] + [between(T[-1], T[0])])
    seq = np.diag([1 / 0.02 ** 2, 1 / 0.02 ** 2, 1 / math.radians(1) ** 2])
    lp = np.diag([1 / 0.05 ** 2, 1 / 0.05 ** 2, 1 / math.radians(2) ** 2])
    Y = optimize_graph(X, I, J, Z, np.array([seq] * (n - 1) + [lp]))
    Tn = np.array(T)
    avant = np.hypot(*(X[:, :2] - Tn[:, :2]).T).max()
    apres = np.hypot(*(Y[:, :2] - Tn[:, :2]).T).max()
    assert avant > 0.5
    assert apres < 0.4 * avant
    assert abs(math.degrees(float(np.angle(np.exp(1j * (Y[-1, 2] - Tn[-1, 2])))))) < 3.0


def test_parcours_insensible_au_bruit_a_l_arret():
    """Minutes d'attente avant l'essai : le bruit du recalage ne doit pas éloigner le départ."""
    from au516_nav.nav_core.lidarmap import LidarMapper
    rng = np.random.default_rng(0)
    a = np.linspace(-math.pi, math.pi, 720, endpoint=False)
    pts = np.column_stack((1.5 * np.cos(a), 1.0 * np.sin(a)))  # boîte elliptique autour de la voiture
    M = LidarMapper()
    for _ in range(3000):
        M.step(pts + rng.normal(0, 0.005, pts.shape), (0.0, 0.0, 0.0))
    assert M.kf[-1]['travel'] < 0.05
