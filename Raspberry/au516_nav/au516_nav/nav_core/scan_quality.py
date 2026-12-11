"""Observation LiDAR et réarmement, indépendants de ROS.

Un impact et un +inf (absence de retour déclarée par le pilote) sont observés.
NaN, zéro, -inf et hors plage restent inconnus. La couverture accompagne les
points : une liste d'impacts vide ne suffit jamais à certifier l'espace libre.
"""

import math
from collections import deque
import numpy as np


class ObservedPoints(np.ndarray):
    def __new__(cls, points, observation):
        obj = np.asarray(points, dtype=float).reshape(-1, 2).view(cls)
        obj.observation = observation
        return obj

    def __array_finalize__(self, source):
        self.observation = getattr(source, 'observation', None)
        self.forward_observation = getattr(source, 'forward_observation', None)


class ScanObservation:
    def __init__(self, ranges, angle_min, increment, range_min, range_max,
                 vehicle, inf_is_free=True):
        self.vehicle = vehicle
        self.increment = abs(increment)
        self.signed_increment = increment
        r = np.asarray(ranges, dtype=float)
        self.angles = angle_min + increment * np.arange(len(r)) + vehicle.laser_yaw
        hit = np.isfinite(r) & (r >= range_min) & (r <= range_max)
        self.valid = hit | (np.isposinf(r) & inf_is_free)
        self.reach = np.where(hit, r, np.where(self.valid, range_max, 0.0))
        # Une mesure sur le châssis n'observe pas l'espace situé derrière lui.
        x = self.reach * np.cos(self.angles) + vehicle.laser_x
        y = self.reach * np.sin(self.angles) + vehicle.laser_y
        body = hit & (x > -vehicle.rear_overhang) & (x < vehicle.front_overhang) & (abs(y) < vehicle.width / 2)
        self.valid &= ~body

    def observed(self, xy):
        """Points couverts par un rayon proche, avant son impact ou sa portée.

        Tolérance angulaire limitée à 1,5 pas, pour quelques rayons isolés perdus.
        Les empreintes restent échantillonnées comme les tests de collision.
        """
        xy = np.asarray(xy)
        dx = xy[:, 0] - self.vehicle.laser_x
        dy = xy[:, 1] - self.vehicle.laser_y
        a = np.arctan2(dy, dx)
        return self._covered(a, np.hypot(dx, dy))

    def blind(self, xy):
        relative = np.asarray(xy) - (self.vehicle.laser_x, self.vehicle.laser_y)
        angles = np.arctan2(relative[:, 1], relative[:, 0])
        return ~self._covered(angles, np.zeros(len(angles)))

    def chassis_shadow(self, xy):
        delta = np.asarray(xy) - (self.vehicle.laser_x, self.vehicle.laser_y)
        return (delta[:, 0] < -.5 * np.hypot(delta[:, 0], delta[:, 1])) & self.blind(xy)

    def _covered(self, angles, distances):
        middle = (self.angles[0] + self.angles[-1]) / 2
        wrapped = middle + (angles - middle + math.pi) % (2 * math.pi) - math.pi
        idx = np.rint((wrapped - self.angles[0]) / self.signed_increment).astype(int)
        candidates = idx[:, None] + np.array([-1, 0, 1])
        inside = (candidates >= 0) & (candidates < len(self.angles))
        candidates = np.clip(candidates, 0, len(self.angles) - 1)
        diff = abs((angles[:, None] - self.angles[candidates] + math.pi) % (2 * math.pi) - math.pi)
        ok = inside & self.valid[candidates] & (diff <= min(1.5 * self.increment, math.radians(2)))
        return (ok & (distances[:, None] <= self.reach[candidates] + 0.01)).any(axis=1)

    def front_coverage(self):
        # Échantillon fixe : un scan partiel ne peut pas obtenir 100 % en
        # divisant seulement par les rayons qu'il contient.
        a = np.linspace(-math.pi / 3, math.pi / 3, 121)
        return float(self._covered(a, np.zeros(len(a))).mean())


class ScanGate:
    """Horodatage source monotone, fraîcheur et plusieurs scans avant reprise."""
    def __init__(self, timeout=0.5, recovery_scans=3):
        self.timeout, self.recovery_scans = timeout, recovery_scans
        self.last_stamp = self.last_valid_time = None
        self.good = 0

    def reject(self, reason):
        self.good = 0
        return reason

    def check(self, now, stamp, valid):
        if not math.isfinite(stamp) or stamp <= 0 or now - stamp > self.timeout or stamp - now > 0.05:
            return self.reject('SCAN_STALE')
        if self.last_stamp is not None and stamp <= self.last_stamp:
            return self.reject('SCAN_STALE')
        self.last_stamp = stamp
        if not valid:
            return self.reject('SCAN_INVALID')
        if self.last_valid_time is not None and now - self.last_valid_time > self.timeout:
            self.good = 0
        self.last_valid_time = now
        self.good += 1
        return None if self.good >= self.recovery_scans else 'SCAN_RECOVERING'


def _rotation(angle):
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, s], [-s, c]])


class _ForwardObservation:
    def __init__(self, current, pose, earlier):
        self.current, self.pose, self.earlier = current, pose, earlier

    def observed(self, xy):
        known = self.current.observed(xy)
        if known.all():
            return known
        blind = ~known & self.current.chassis_shadow(xy)
        world = xy[blind] @ _rotation(self.pose[2]) + self.pose[:2]
        if len(world):
            votes = np.zeros(len(world), dtype=int)
            for old_pose, observation in self.earlier:
                previous = (world - old_pose[:2]) @ _rotation(-old_pose[2])
                votes += observation.observed(previous)
            known[blind] = votes >= 2
        return known


class ForwardScanHistory:
    """Deux observations récentes et distinctes pour le balayage latéral avant.

    Le cache complète uniquement le secteur aveugle actuel. Il ne valide ni le
    recul, ni un point derrière un impact actuel. Les scans sont conservés dans
    le repère odom continu, jamais dans la carte corrigée par le SLAM.
    """

    def __init__(self, max_age=3.0, spacing=0.065):
        self.max_age, self.spacing = max_age, spacing
        self.samples = deque(maxlen=64)

    def add(self, points, stamp, pose):
        if pose is None:
            self.samples.clear()
            return
        if self.samples:
            last_stamp, previous, _ = self.samples[-1]
            if (stamp <= last_stamp or math.dist(pose[:2], previous[:2]) > .15
                    or abs(math.remainder(pose[2] - previous[2], math.tau)) > .35):
                self.samples.clear()
        while self.samples and stamp - self.samples[0][0] > self.max_age:
            self.samples.popleft()
        earlier = []
        last = pose
        for _, previous, observation in reversed(self.samples):
            if math.dist(last[:2], previous[:2]) >= self.spacing:
                earlier.append((previous, observation))
                last = previous
        if len(earlier) >= 2:
            points.forward_observation = _ForwardObservation(points.observation, pose, earlier)
        self.samples.append((stamp, pose, points.observation))


def coherent_scan(ranges, angle_min, angle_max, increment, range_min, range_max):
    vals = (angle_min, angle_max, increment, range_min, range_max)
    return (len(ranges) >= 3 and all(math.isfinite(x) for x in vals)
            and increment != 0 and 0 < range_min < range_max
            and abs(increment) <= math.radians(2)
            and abs(increment) * (len(ranges) - 1) <= 2 * math.pi + abs(increment)
            and abs(angle_max - angle_min - increment * (len(ranges) - 1)) <= abs(increment) * 0.1)
