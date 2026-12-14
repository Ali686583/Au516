"""
Trajectoire de course (tours 2 et suivants) en boucle fermée sur l'anneau, sans ROS.

Run: python3 -m pytest test/test_race.py -v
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
from au516_nav.nav_core.race import RACE, race_step, RaceLine, RaceParams  # noqa: E402
from au516_nav.nav_core.sim2d import Car, World  # noqa: E402
from au516_nav.nav_core.worlds import SCENARIOS  # noqa: E402
import numpy as np  # noqa: E402,I100
import pytest  # noqa: E402

V, P = VehicleParams(), NavParams()
DT = 0.1  # le LiDAR tourne à 10 Hz


def box(x0, y0, x1, y1):
    return [(x0, y0, x1, y0), (x1, y0, x1, y1), (x1, y1, x0, y1), (x0, y1, x0, y0)]


def run_ring(race_enabled, duration, obstacle_after_lap1=None, seed=0, drift=0.0, icp=True):
    """
    Fait rouler la voiture sur l'anneau ; renvoie (RaceLine, états, collision).

    drift : glissement du repère map en m pour 150 s (le SLAM a glissé d'environ 0,25 m en 150 s
    dans la simulation ROS complète).
    """
    segs, (x, y, yaw) = SCENARIOS['ring']()
    world, car = World(segs), Car(V, x, y, yaw)
    nav = LocalNavigator(V, P, DeadEndMemory(P.deadend_memory_radius))
    params = RaceParams(enabled=race_enabled, icp_iterations=4 if icp else 0)
    race = RaceLine(V, P, params)
    rng = np.random.default_rng(seed)
    delta, states = 0.0, []
    for k in range(int(duration / DT)):
        lx, ly, lyaw = car.laser_pose()
        r, amin, inc = world.raycast(lx, ly, lyaw, noise=0.01, rng=rng)
        pts = scan_to_points(r, amin, inc, 0.05, 12.0, V)
        g = drift * k * DT / 150.0
        th = math.radians(3.0) * g / 0.25
        c, s = math.cos(th), math.sin(th)
        pose = (0.8 * g + c * car.x - s * car.y, 0.6 * g + s * car.x + c * car.y, car.yaw + th)
        out = nav.step(pts, DT, pose=pose)
        if race_enabled:
            out, lap = race_step(race, nav, out, pts, pose, True, DT, k * DT)
        else:
            lap = race.update(pose, k * DT, pts)  # chronométrage seulement
        if lap is not None and obstacle_after_lap1 and race.laps == 1:
            world = World(segs + obstacle_after_lap1)
        _, delta = twist_to_ackermann(out.v, out.omega, V, delta)
        car.step(out.v, delta, DT)
        states.append((race.laps, out.state))
        if world.collides(car.polygon()):
            return race, states, True
    return race, states, False


@pytest.fixture(scope='module')
def reactive():
    return run_ring(False, 160)


@pytest.fixture(scope='module')
def racing():
    return run_ring(True, 160)


def test_race_line_is_built_after_lap_1(racing):
    race, _, collision = racing
    assert not collision
    assert race.ready and race.laps >= 3
    assert race.speed.max() <= RaceParams().v_max + 1e-9
    assert race.speed.min() < race.speed.max()  # ralentit dans les virages


def test_speed_profile_respects_grip_circle(racing):
    # freiner ou accélérer en virage : (a_long / a_long_max)² + (a_lat / a_lat_max)² <= 1
    race, _, _ = racing
    p = race.p
    v, k = race.speed, race.curv
    a_long = (np.roll(v, -1) ** 2 - v ** 2) / (2 * race.ds)
    lim = np.where(a_long < 0, p.d_max, p.a_max)
    use = np.hypot(a_long / lim, v ** 2 * np.abs(k) / p.a_lat_max)
    assert use.max() <= 1.0 + 1e-6


def test_race_speed_follows_profile(racing):
    # la vitesse de course doit suivre le profil : tour réel proche du temps théorique
    # (avant correction de race_step, la vitesse plafonnait vers 70 % du profil : +48 %)
    race, _, _ = racing
    theory = float(np.sum(race.ds / race.speed))
    assert np.mean(race.lap_times[1:3]) < 1.1 * theory


def test_optimized_line_keeps_clearance(racing):
    # la trajectoire optimisée reste à distance des vrais murs (tolérance : grille de 5 cm)
    race, _, _ = racing
    assert race.opt_info is not None and 'mu' in race.opt_info  # optimisation acceptée
    segs, _ = SCENARIOS['ring']()
    a, b = np.array([sg[:2] for sg in segs]), np.array([sg[2:] for sg in segs])
    p = race.path[:, None, :]
    ab = b - a
    t = np.clip(((p - a) * ab).sum(axis=2) / (ab * ab).sum(axis=1), 0.0, 1.0)
    d = np.hypot(*(p - (a + t[..., None] * ab)).transpose(2, 0, 1)).min(axis=1)
    assert d.min() > race.p.wall_clearance - 0.06
    assert np.abs(race.curv).max() <= V.max_curvature


def test_laps_2_and_more_are_faster(reactive, racing):
    base, _, base_collision = reactive
    race, states, collision = racing
    assert not base_collision and not collision
    base_lap = np.mean(base.lap_times[1:3])
    race_lap = np.mean(race.lap_times[1:3])
    assert race_lap < 0.8 * base_lap  # au moins 20 % plus rapide (mesuré : environ -47 %)
    after = [s for lap, s in states if lap >= 1]
    assert after.count(RACE) / len(after) > 0.9  # la trajectoire est vraiment suivie


def test_new_obstacle_on_the_line_is_avoided():
    obstacle = box(3.55, 0.0, 4.0, 0.3)  # sur la ligne droite de droite, côté extérieur
    race, states, collision = run_ring(True, 160, obstacle_after_lap1=obstacle)
    assert not collision
    assert race.laps >= 3  # la course continue
    after = [s for lap, s in states if lap >= 1]
    assert 'DRIVE' in after  # le réactif a repris la main pour contourner
    assert after.count(RACE) / len(after) > 0.5


def test_race_disabled_changes_nothing():
    # race.enabled = false : race_step n'est pas appelé par local_navigator, et RaceLine ne
    # commande rien tant que la trajectoire n'existe pas
    race = RaceLine(V, P, RaceParams())
    assert RaceParams().enabled is False
    assert not race.ready


def test_racing_line_survives_slam_drift(reactive):
    # le repère map glisse de 0,5 m en 150 s : le recalage sur les murs du tour 1 garde la
    # trajectoire alignée (sans recalage : environ 40 % du temps en course et des tours plus lents)
    race, states, collision = run_ring(True, 160, drift=0.5)
    assert not collision
    after = [s for lap, s in states if lap >= 1]
    assert after.count(RACE) / len(after) > 0.9
    assert np.mean(race.lap_times[1:3]) < 0.9 * np.mean(reactive[0].lap_times[1:3])
