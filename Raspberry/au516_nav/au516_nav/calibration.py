"""Calibration commune aux lanceurs manuel, autonome et simulation."""
import math
from pathlib import Path
import yaml
from .nav_core import VehicleParams, NavParams, update_dataclass


def interp(x, xs, ys):
    if not math.isfinite(x):
        raise ValueError('Consigne non finie')
    if x <= xs[0]:
        return ys[0]
    for i in range(1, len(xs)):
        if x <= xs[i]:
            f = (x - xs[i - 1]) / (xs[i] - xs[i - 1])
            return ys[i - 1] + f * (ys[i] - ys[i - 1])
    return ys[-1]


class SteeringCalibration:
    def __init__(self, pulses, angles):
        if len(pulses) < 2 or len(pulses) != len(angles):
            raise ValueError('Table de braquage incomplète')
        self.pulses, self.angles = list(pulses), list(angles)
        if not all(math.isfinite(x) for x in self.pulses + self.angles):
            raise ValueError('Calibration non finie')
        if not all(a < b for a, b in zip(pulses, pulses[1:])):
            raise ValueError('PWM non strictement croissants')
        if not all(a > b for a, b in zip(angles, angles[1:])):
            raise ValueError('Angles non strictement décroissants')
        if not min(angles) < 0 < max(angles):
            raise ValueError('Le neutre doit être encadré')

    def pulse(self, angle):
        return interp(angle, self.angles[::-1], self.pulses[::-1])

    def angle(self, pulse):
        return interp(pulse, self.pulses, self.angles)


def load_physical(share):
    with open(Path(share) / 'config' / 'physical.yaml', encoding='utf-8') as f:
        config = yaml.safe_load(f)
    vehicle, bridge = config['vehicle'], config['bridge']
    for name in ('wheelbase', 'track', 'width', 'front_overhang', 'rear_overhang', 'max_steer', 'max_steer_right'):
        if not math.isfinite(vehicle[name]) or vehicle[name] <= 0:
            raise ValueError('Dimension invalide : ' + name)
    for name in ('laser_x', 'laser_y', 'laser_yaw'):
        if not math.isfinite(vehicle[name]):
            raise ValueError('TF invalide : ' + name)
    for name in ('wheel_diameter', 'ticks_per_rev'):
        if not math.isfinite(bridge[name]) or bridge[name] <= 0:
            raise ValueError('Calibration invalide : ' + name)
    cal = SteeringCalibration(bridge['steer_cal_us'], bridge['steer_cal_rad'])
    if not math.isclose(cal.pulse(0), bridge['servo_center_us'], abs_tol=0.5):
        raise ValueError('Neutre incompatible avec la table')
    if not math.isclose(max(cal.angles), vehicle['max_steer']) or not math.isclose(-min(cal.angles), vehicle['max_steer_right']):
        raise ValueError('Limites de braquage incompatibles')
    return config


def vehicle_parameters(config):
    return {'vehicle.' + k: v for k, v in config['vehicle'].items()}


def bridge_parameters(config):
    return dict(config['bridge'], **{k: config['vehicle'][k] for k in ('wheelbase', 'track', 'max_steer', 'max_steer_right')})


def laser_arguments(config):
    v = config['vehicle']
    return ['--x', str(v['laser_x']), '--y', str(v['laser_y']), '--z', str(config['laser_z']),
            '--yaw', str(v['laser_yaw']), '--frame-id', 'base_link', '--child-frame-id', 'laser']


def simulation_parameters(share):
    """Les tests matériels simulés chargent les mêmes fichiers que les lanceurs."""
    config = load_physical(share)
    with open(Path(share) / 'config' / 'nav.yaml', encoding='utf-8') as f:
        nav = yaml.safe_load(f)['local_navigator']['ros__parameters']['nav']
    return update_dataclass(VehicleParams(), config['vehicle']), update_dataclass(NavParams(), nav)
