"""
Optimisation de la trajectoire de course (nav_core/raceline_opt.py), sans simulation ni ROS.

Run: python3 -m pytest test/test_raceline_opt.py -v
"""

import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from au516_nav.nav_core import NavParams, VehicleParams  # noqa: E402
from au516_nav.nav_core.race import RaceLine, RaceParams  # noqa: E402
from au516_nav.nav_core.raceline_opt import offset_bounds, solve_offsets  # noqa: E402
import numpy as np  # noqa: E402,I100

V, P = VehicleParams(), NavParams()


def oval(n=200, a=3.0, b=1.5):
    t = np.linspace(0, 2 * np.pi, n, endpoint=False)
    return np.column_stack((a * np.cos(t), b * np.sin(t)))


def oval_walls(width=1.0):
    """Murs d'une piste ovale de largeur constante, en cases de 5 cm (comme au tour 1)."""
    cells = set()
    t = np.linspace(0, 2 * np.pi, 4000, endpoint=False)
    for k in (-width / 2, width / 2):
        x, y = (3.0 + k) * np.cos(t), (1.5 + k) * np.sin(t)
        cells.update(zip(np.floor(x / 0.05).astype(int), np.floor(y / 0.05).astype(int)))
    return cells


def test_bounds_respect_clearance():
    # une piste droite de 1 m entre y = -0.5 et y = +0.5 : décalages permis = [-0.25, 0.25]
    path = np.column_stack((np.linspace(0, 5, 50), np.zeros(50)))
    normals = np.tile([0.0, 1.0], (50, 1))

    def dist(xy):
        return 0.5 - np.abs(xy[:, 1])

    lo, hi, squeezed = offset_bounds(path, normals, dist, 0.25, 0.8)
    assert squeezed == 0
    assert np.allclose(lo, -0.25, atol=0.026) and np.allclose(hi, 0.25, atol=0.026)


def test_solver_stays_in_bounds():
    ref = oval()
    n = ref / np.hypot(ref[:, 0], ref[:, 1])[:, None]
    lo, hi = np.full(len(ref), -0.2), np.full(len(ref), 0.1)
    a = solve_offsets(ref, n, lo, hi, mu=4.0, ds=0.1, iterations=300)
    assert (a >= lo - 1e-12).all() and (a <= hi + 1e-12).all()


def test_optimized_line_is_not_slower_and_keeps_clearance():
    walls = oval_walls()
    built = {}
    for optimize in (False, True):
        race = RaceLine(V, P, RaceParams(enabled=True, optimize=optimize))
        race.build(oval(), walls)
        built[optimize] = race
    old, new = built[False], built[True]
    t_old = np.sum(old.ds / old.speed)
    t_new = np.sum(new.ds / new.speed)
    assert new.opt_info is not None and 'mu' in new.opt_info
    assert t_new <= t_old + 1e-6
    d = new._wall_distance(new.path)
    assert d.min() > new.p.wall_clearance - 0.05
    assert np.abs(new.curv).max() <= V.max_curvature


def test_background_build_does_not_block():
    # background=True : calcul dans un processus séparé, update() n'attend pas
    race = RaceLine(V, P, RaceParams(enabled=True), background=True)
    race.walls = oval_walls()
    ref = oval(400)
    yaw = np.arctan2(np.roll(ref, -1, 0)[:, 1] - ref[:, 1], np.roll(ref, -1, 0)[:, 0] - ref[:, 0])
    t = 0.0
    for k in range(len(ref) + 5):
        i = k % len(ref)
        lap = race.update((ref[i, 0], ref[i, 1], yaw[i]), t)
        t += 0.1
        if lap is not None:
            break
    assert lap is not None and not race.ready and race.building
    for _ in range(300):  # au plus 30 s
        race.poll()
        if race.ready:
            break
        time.sleep(0.1)
    assert race.ready and not race.building
    assert race.opt_info is not None and 'mu' in race.opt_info
    assert race.lookup is not None  # recalage ICP possible
