"""Calibration, limites de commande et simulation avec réglages réels."""
import math
import sys
from pathlib import Path
import pytest

SHARE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SHARE))
from au516_nav.calibration import (SteeringCalibration, load_physical, simulation_parameters,
                                    bridge_parameters, vehicle_parameters, laser_arguments)
from au516_nav.nav_core import VehicleParams, NavParams
from au516_nav.nav_core.control import SpeedController, twist_to_ackermann


def calibration():
    c = load_physical(SHARE)['bridge']
    return SteeringCalibration(c['steer_cal_us'], c['steer_cal_rad'])


@pytest.mark.parametrize('pulse', [1000, 1200, 1451, 1500, 1750, 2000])
def test_pwm_round_trip(pulse):
    c = calibration()
    assert c.pulse(c.angle(pulse)) == pytest.approx(pulse)


def test_center_signs_and_asymmetric_saturation():
    c = calibration()
    assert c.pulse(0) == 1451
    assert c.angle(1500) < 0
    assert c.pulse(10) == 1000
    assert c.pulse(-10) == 2000
    v, p = simulation_parameters(SHARE)
    assert twist_to_ackermann(.1, 10, v)[1] == v.steer_left
    assert twist_to_ackermann(.1, -10, v)[1] == -v.steer_right
    assert v.curvature_limit(1) > v.curvature_limit(-1)


@pytest.mark.parametrize('pulses,angles', [([1], [0]), ([1, 1], [.2, -.2]),
    ([1, 2, 3], [.2, -.2, 0]), ([1, 2], [math.nan, -.2]), ([1, 2], [.1, .2])])
def test_invalid_calibration_rejected(pulses, angles):
    with pytest.raises(ValueError):
        SteeringCalibration(pulses, angles)


def test_shared_physical_values_and_real_simulation_config():
    c = load_physical(SHARE)
    v, p = simulation_parameters(SHARE)
    assert bridge_parameters(c)['ticks_per_rev'] == 1375
    assert bridge_parameters(c)['wheelbase'] == v.wheelbase
    assert vehicle_parameters(c)['vehicle.laser_x'] == .22
    args = laser_arguments(c)
    assert float(args[args.index('--yaw') + 1]) == v.laser_yaw
    observed_right = math.atan(v.wheelbase * math.radians(55.4) / .606)
    assert v.max_steer_right == pytest.approx(observed_right, abs=.0001)
    assert calibration().angle(2000) == -v.max_steer_right
    observed_left = math.atan(v.wheelbase * math.radians(71.5) / .605)
    assert v.max_steer == pytest.approx(observed_left, abs=.0001)
    assert calibration().angle(1000) == v.max_steer
    assert p.reverse_needs_map and p.safety_margin == .02 and p.v_max == .3


def test_vmin_does_not_override_obstacle_or_curvature_or_narrow_limit():
    v, p = VehicleParams(), NavParams(v_min=.3, v_narrow=.05, a_lat_max=.001)
    ctrl = SpeedController(v, p)
    speed, _, _ = ctrl.compute(0, p.stop_distance + .001, 1., False, .1)
    assert speed < .01
    ctrl.v = .5
    speed, _, _ = ctrl.compute(0, 5., 5., True, .01, kappa=2.)
    assert speed <= min(.05, math.sqrt(.001 / 2))
    speed, _, _ = ctrl.compute(0, 5., 0., False, .01)
    assert speed == 0


@pytest.mark.parametrize('width', [.40, .45, .50, .55, .60])
def test_real_config_straight_corridors_with_rear_mask(width):
    import numpy as np
    from au516_nav.nav_core import LocalNavigator, scan_to_points
    from au516_nav.nav_core.sim2d import World, Car
    v, p = simulation_parameters(SHARE)
    world = World([(-1, -width/2, 4, -width/2), (-1, width/2, 4, width/2)])
    car, nav = Car(v), LocalNavigator(v, p)
    for _ in range(20):
        lx, ly, lyaw = car.laser_pose()
        r, amin, inc = world.raycast(lx, ly, lyaw, n_beams=720)
        body_angle = amin + inc * np.arange(len(r)) + v.laser_yaw
        r[np.cos(body_angle) < -math.cos(math.pi/6)] = np.nan
        points = scan_to_points(r, amin, inc, .05, 12., v, observed=True)
        assert points.observation.front_coverage() > .9
        out = nav.step(points, .1, pose=(car.x, car.y, car.yaw))
        _, delta = twist_to_ackermann(out.v, out.omega, v)
        car.step(out.v, delta, .1)
        assert not world.collides(car.polygon())
        assert out.v >= 0  # aucun recul avec arrière masqué / sans carte
    assert car.x > .1
