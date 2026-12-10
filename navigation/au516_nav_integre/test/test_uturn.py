"""
Demi-tour en impasse : réussite selon la largeur, jamais de collision (sans ROS).

LiDAR à 10 Hz et pose en retard d'un scan, comme sur le robot.
Run: python3 -m pytest test/test_uturn.py -v
"""

import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from au516_nav.nav_core import (  # noqa: E402
    DeadEndMemory,
    LocalNavigator,
    NavParams,
    scan_to_points,
    twist_to_ackermann,
    VehicleParams,
)
from au516_nav.nav_core.sim2d import Car, World  # noqa: E402
from au516_nav.nav_core.worlds import dead_end  # noqa: E402
import numpy as np  # noqa: E402,I100
import pytest  # noqa: E402

V, P = VehicleParams(), NavParams()
DT = 0.1


def u_turn(width, seed):
    """Renvoie 'réussi', 'arrêt sûr', 'bloqué' ou 'collision'."""
    segs, (x, y, yaw) = dead_end(width)
    rng = np.random.default_rng(seed)
    car = Car(V, x, y + rng.normal(0, 0.05), yaw + rng.normal(0, 0.05))
    world = World(segs)
    nav = LocalNavigator(V, P, DeadEndMemory(P.deadend_memory_radius))
    delta, poses, states = 0.0, [], set()
    for _ in range(int(70 / DT)):
        lx, ly, lyaw = car.laser_pose()
        r, amin, inc = world.raycast(lx, ly, lyaw, noise=0.01, rng=rng)
        pts = scan_to_points(r, amin, inc, 0.05, 12.0, V)
        poses.append((car.x, car.y, car.yaw))
        out = nav.step(pts, DT, pose=poses[max(0, len(poses) - 2)])
        states.add(out.state)
        _, delta = twist_to_ackermann(out.v, out.omega, V, delta)
        car.step(out.v, delta, DT)
        if world.collides(car.polygon()):
            return 'collision'
        if car.x < -2.0 and math.cos(car.yaw) < -0.9:
            return 'réussi'
    return 'arrêt sûr' if 'STOPPED' in states else 'bloqué'


@pytest.mark.parametrize('width', [1.6, 1.3, 1.1, 1.0])
@pytest.mark.parametrize('seed', [0, 1, 2])
def test_u_turn_succeeds(width, seed):
    # avant la correction (angle de marche arrière cumulé au lieu de par manœuvre), la voiture
    # abandonnait dès 1,3 m et à chaque fois à 1,1 m
    assert u_turn(width, seed) == 'réussi'


@pytest.mark.parametrize('seed', [0, 1, 2])
def test_too_narrow_dead_end_stops_safely(seed):
    assert u_turn(0.8, seed) == 'arrêt sûr'  # impossible : on s'arrête, sans toucher
