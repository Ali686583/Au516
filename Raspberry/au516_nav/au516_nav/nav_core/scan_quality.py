"""Observation LiDAR et réarmement, indépendants de ROS.

Un impact et un +inf (absence de retour déclarée par le pilote) sont observés.
NaN, zéro, -inf et hors plage restent inconnus. La couverture accompagne les
points : une liste d'impacts vide ne suffit jamais à certifier l'espace libre.
"""

import math
import numpy as np


class ObservedPoints(np.ndarray):
    def __new__(cls, points, observation):
        obj = np.asarray(points, dtype=float).reshape(-1, 2).view(cls)
        obj.observation = observation
        return obj

    def __array_finalize__(self, source):
        self.observation = getattr(source, 'observation', None)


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


def coherent_scan(ranges, angle_min, angle_max, increment, range_min, range_max):
    vals = (angle_min, angle_max, increment, range_min, range_max)
    return (len(ranges) >= 3 and all(math.isfinite(x) for x in vals)
            and increment != 0 and 0 < range_min < range_max
            and abs(increment) <= math.radians(2)
            and abs(increment) * (len(ranges) - 1) <= 2 * math.pi + abs(increment)
            and abs(angle_max - angle_min - increment * (len(ranges) - 1)) <= abs(increment) * 0.1)
