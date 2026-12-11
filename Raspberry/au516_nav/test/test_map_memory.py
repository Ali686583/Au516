"""Tests de l'exploitation de la carte SLAM et de la mémoire d'impasses (sans ROS)."""

import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from au516_nav.nav_core import VehicleParams, NavParams  # noqa: E402
from au516_nav.nav_core import LocalNavigator, GridMap, DeadEndMemory  # noqa: E402
from au516_nav.nav_core.geometry import scan_to_points, analyse_strips  # noqa: E402
from au516_nav.nav_core.sim2d import World, Car  # noqa: E402
from au516_nav.nav_core.worlds import t_junction, rasterize  # noqa: E402

V, P = VehicleParams(), NavParams()


def setup():
    segs, (x, y, yaw) = t_junction()
    world, car = World(segs), Car(V, 3.0, y, yaw)
    lx, ly, lyaw = car.laser_pose()
    r, amin, inc = world.raycast(lx, ly, lyaw)
    pts = scan_to_points(r, amin, inc, 0.05, 12.0, V)
    return segs, car, pts


def chosen_side(nav, pts, car, gm=None):
    strips = analyse_strips(pts, V, P)
    passages = nav.find_passages(strips, (car.x, car.y, car.yaw), gm)
    return np.sign(nav.select(passages).direction), passages


def test_deadend_memory_redirects_choice():
    segs, car, pts = setup()
    mem = DeadEndMemory(P.deadend_memory_radius)
    nav = LocalNavigator(V, P, mem)
    side0, passages = chosen_side(nav, pts, car)
    assert len(passages) >= 2  # gauche et droite détectées
    mem.add(3.5, 1.6 * side0)  # la branche choisie est une impasse connue
    nav2 = LocalNavigator(V, P, mem)
    side1, _ = chosen_side(nav2, pts, car)
    assert side1 == -side0


def test_unknown_area_not_treated_as_free():
    segs, car, pts = setup()
    grid, (x0, y0, res) = rasterize(segs)
    # moitié droite du carrefour inconnue sur la carte
    j_mid = int((0.0 - y0) / res)
    grid[:j_mid, int((3.0 - x0) / res):] = -1
    gm = GridMap(grid.ravel(), grid.shape[1], grid.shape[0], res, x0, y0)
    nav = LocalNavigator(V, P, None)
    side, passages = chosen_side(nav, pts, car, gm)
    assert side > 0  # préfère la branche connue (gauche)
    right = [q for q in passages if q.direction < 0]
    assert right and right[0].unknown > 0.3


def test_map_obstacle_blocks_direction():
    segs, car, pts = setup()
    grid, (x0, y0, res) = rasterize(segs + [(3.0, 0.6, 4.0, 0.6)])  # obstacle connu à gauche
    gm = GridMap(grid.ravel(), grid.shape[1], grid.shape[0], res, x0, y0)
    nav = LocalNavigator(V, P, None)
    side, _ = chosen_side(nav, pts, car, gm)
    assert side < 0


def _grid(fill, size=40, res=0.025):
    g = np.full((size, size), fill, dtype=np.int16)
    return GridMap(g.ravel(), size, size, res, -size * res / 2, -size * res / 2)


def test_reverse_forbidden_into_unknown():
    """Arrière aveugle : pas de recul sans carte, ni vers une zone jamais vue."""
    nav = LocalNavigator(V, P, None)
    assert nav._reverse_map_room(0.0) == 0.0  # pas de carte
    nav.pose, nav.gridmap = (0.0, 0.0, 0.0), _grid(-1)
    assert nav._reverse_map_room(0.0) == 0.0  # tout inconnu
    nav.gridmap = _grid(0)
    assert nav._reverse_map_room(0.0) >= 0.2  # tout libre et connu


def test_reverse_stops_before_unknown_or_obstacle():
    g = np.zeros((40, 40), dtype=np.int16)
    g[:, :8] = -1  # x < -0.30 m : inconnu
    gm = GridMap(g.ravel(), 40, 40, 0.025, -0.5, -0.5)
    nav = LocalNavigator(V, P, None)
    nav.pose, nav.gridmap = (0.0, 0.0, 0.0), gm
    room = nav._reverse_map_room(0.0)
    # arrière à -0.06 m, marge 0.03 : la zone inconnue commence à -0.30 m -> ~0.2 m de recul
    assert 0.14 <= room <= 0.22
    g[:, :] = 0
    g[:, 12:14] = 100  # mur vers x = -0.2 m
    nav.gridmap = GridMap(g.ravel(), 40, 40, 0.025, -0.5, -0.5)
    assert nav._reverse_map_room(0.0) <= 0.12


def test_turn_side_aims_at_opening_beyond_60deg():
    """Coin en L : mur devant et à droite, le couloir repart vers la gauche (~90°)."""
    pts = []
    for y in np.linspace(-0.02, 1.6, 90):  # mur devant (continue le long du nouveau couloir)
        pts.append((0.42, y))
    for x in np.linspace(0.42, 0.75, 15):  # petite alcôve à l'avant droit (moins profonde)
        pts.append((x, -0.02))
    for y in np.linspace(-0.25, -0.02, 10):
        pts.append((0.75, y))
    for x in np.linspace(-0.4, 0.75, 50):  # mur à droite
        pts.append((x, -0.25))
    for x in np.linspace(-0.4, -0.05, 15):  # mur gauche du couloir d'arrivée...
        pts.append((x, 0.25))
    for y in np.linspace(0.25, 1.6, 50):  # ...qui tourne : couloir vers la gauche entre x=-0.05 et 0.42
        pts.append((-0.05, y))
    pts = np.array(pts)
    nav = LocalNavigator(V, P, None)
    out = nav.step(pts, 0.1)
    assert out.info['turn_dir'] > math.radians(60)  # ouverture vue hors de l'ancienne fenêtre ±60°
    nav.last_kappa = -0.5  # comme sur la voiture (essai du 2026-12-10) : elle virait à droite
    nav._start_turn(out.info)
    assert nav.turn_side > 0  # vers l'ouverture à gauche, pas dans le sens du virage en cours


def test_current_obstacle_blocks_reverse_even_on_visited_path():
    """Une ancienne trace ne peut pas annuler un obstacle actuel, même présumé parasite."""
    g = np.zeros((40, 40), dtype=np.int16)
    g[:, :4] = -1  # x < -0.40 m : jamais vu
    g[20, 14] = g[17, 11] = 100  # parasites (ligne = y, colonne = x) vers x = -0.15 / -0.22 m, dans la trace
    gm = GridMap(g.ravel(), 40, 40, 0.025, -0.5, -0.5)
    nav = LocalNavigator(V, P, None)
    nav.pose, nav.gridmap = (0.0, 0.0, 0.0), gm
    assert nav._reverse_map_room(0.0) <= 0.12  # sans mémoire du trajet : bloqué par les parasites
    nav.recovery_odom_pose = nav.pose
    for x in np.arange(-0.35, 0.001, 0.02):
        nav.recovery.observe_arrival((float(x), 0.0, 0.0), .1)
    assert nav._reverse_map_room(0.0) <= 0.12  # l'obstacle actuel garde priorité
    nav.pose = nav.recovery_odom_pose = (0.0, 0.4, 0.0)
    g2 = g.copy(); g2[36, 14] = 100
    nav.gridmap = GridMap(g2.ravel(), 40, 40, 0.025, -0.5, -0.5)
    assert nav._reverse_map_room(0.0) <= 0.12


def test_reverse_uses_recently_traversed_unknown_cells_only():
    nav = LocalNavigator(V, P)
    nav.pose = (1., 1., math.pi / 2)
    nav.recovery_odom_pose = (0., 0., 0.)
    for x in np.arange(-.30, .001, .02):
        nav.recovery.observe_arrival((float(x), 0., 0.), .1)
    data = np.zeros((80, 80), dtype=np.int16)
    nav.gridmap = GridMap(data.ravel(), 80, 80, .025, 0., 0.)
    i, j = nav.gridmap.world_to_cell(1., .86)
    data[j, i] = -1
    assert nav._reverse_map_room(0.) >= .20
    data[j, i] = 100
    assert nav._reverse_map_room(0.) < .08
    data[j, i] = -1
    nav.recovery._prune_arrival(7.)
    assert nav._reverse_map_room(0.) < .08
