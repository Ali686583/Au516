"""Recul court et mesuré pour retrouver un arc avant vers l'ouverture choisie."""

import math
from collections import deque
from dataclasses import dataclass

import numpy as np

from .geometry import arc_free


@dataclass
class RecoveryCommand:
    state: str
    reason: str
    speed: float = 0.0
    curvature: float = 0.0
    rear_free: float = 0.0
    forward_free: float = 0.0


class RearMapObservation:
    """Complète seulement l'ombre du châssis avec des cellules libres du SLAM."""

    def __init__(self, lidar, grid, map_pose, earlier_observation=None, traversed=None):
        self.lidar, self.grid, self.map_pose = lidar, grid, map_pose
        self.earlier = earlier_observation
        self.traversed = traversed

    def observed(self, xy):
        xy = np.asarray(xy)
        known = self.lidar.observed(xy)
        if self.earlier is not None:
            known |= self.earlier.observed(xy)
        shadow = ~known & self.lidar.chassis_shadow(xy)
        if np.any(shadow):
            x, y, yaw = self.map_pose
            c, s = math.cos(yaw), math.sin(yaw)
            world = xy[shadow] @ np.array([[c, s], [-s, c]]) + [x, y]
            known[shadow] = self.grid.known_free(world, traversed=self.traversed)
        return known


class ReverseRecovery:
    speed = .06
    tight_speed = .03
    step_distance = .08
    max_distance = .20
    stop_time = .40
    progress_timeout = 1.5
    progress_min_distance = .012
    settling_max_drift = .04
    forward_required = .32
    forward_target = .46
    rear_required = .06
    normal_speed_clearance = .12

    @classmethod
    def speed_for_clearance(cls, room):
        if not math.isfinite(room) or room < cls.rear_required:
            return 0.0
        return cls.tight_speed if room < cls.normal_speed_clearance else cls.speed

    def __init__(self):
        self.phase = None
        self.phase_time = self.distance = self.step_start = 0.0
        self.progress_time = self.progress_distance = self.settling_drift = 0.0
        self.previous = None
        self.side = self.reverse_curvature = 0.0
        self.reason = ''
        self.trigger = None
        self.departure = None
        self.departure_curvature = None
        self.interrupted_reversing = False
        self.retry_curvature = None
        self.arrival = deque(maxlen=32)
        self.arrival_curvature = None
        self.arrival_clock = 0.0

    def _prune_arrival(self, dt):
        self.arrival_clock += dt
        while self.arrival and self.arrival_clock - self.arrival[0][0] > 6.0:
            self.arrival.popleft()
        if not self.arrival:
            self.arrival_curvature = None

    def traversed(self, xy, vehicle, map_pose, odom_pose):
        """Points recouverts par le couloir intérieur entre les roues à l'aller."""
        if not self.arrival:
            return np.zeros(len(xy), dtype=bool)
        yaw = odom_pose[2] - map_pose[2]
        c, s = math.cos(yaw), math.sin(yaw)
        odom = (xy - map_pose[:2]) @ np.array([[c, s], [-s, c]]) + odom_pose[:2]
        history = np.asarray([pose for _, pose in self.arrival])
        delta = odom[:, None, :] - history[None, :, :2]
        c, s = np.cos(history[:, 2]), np.sin(history[:, 2])
        along = delta[..., 0] * c + delta[..., 1] * s
        across = -delta[..., 0] * s + delta[..., 1] * c
        half_width = min(vehicle.track, vehicle.width) / 2 - .01
        return ((along >= .01) & (along <= vehicle.wheelbase - .01)
                & (abs(across) <= half_width)).any(axis=1)

    def observe_arrival(self, pose, dt):
        """Estime la courbure du tronçon parcouru juste avant la manœuvre."""
        self._prune_arrival(dt)
        if pose is None or dt > .5:
            self.arrival.clear()
            self.arrival_curvature = None
        if pose is None:
            return
        if self.arrival:
            _, (x, y, yaw) = self.arrival[-1]
            dx, dy = pose[0] - x, pose[1] - y
            distance = math.hypot(dx, dy)
            if distance < .008:
                return
            yaw_change = math.remainder(pose[2] - yaw, math.tau)
            forward = dx * math.cos(yaw) + dy * math.sin(yaw)
            if distance > .10 or abs(yaw_change) > .25 or forward < .8 * distance:
                self.arrival.clear()
                self.arrival_curvature = None
        self.arrival.append((self.arrival_clock, pose))
        self.arrival_curvature = None
        for _, (x, y, yaw) in reversed(self.arrival):
            distance = math.hypot(pose[0] - x, pose[1] - y)
            if distance >= .12:
                self.arrival_curvature = math.remainder(pose[2] - yaw, math.tau) / distance
                break

    def reset_if_progressed(self, pose):
        if self.departure is None or pose is None:
            return
        # Réarmer après avoir dépassé le recul effectué avec un gain mesurable.
        required = max(.14, self.distance + .06)
        if math.dist(pose[:2], self.departure) > required:
            self.departure = None
            self.departure_curvature = None

    def start(self, direction, pose):
        if self.phase is not None or self.departure is not None:
            return False
        self.phase = 'BACKUP_WAIT'
        self.phase_time = self.distance = self.step_start = 0.0
        self.progress_time = self.progress_distance = self.settling_drift = 0.0
        self.previous = pose
        self.side = math.copysign(1.0, direction)
        self.interrupted_reversing = False
        self.retry_curvature = None
        return True

    def interrupt(self):
        """Suspend la marche arrière sans effacer la distance déjà parcourue."""
        if self.phase == 'BACKUP':
            self.interrupted_reversing = True
            self.phase = 'BACKUP_WAIT'
            self.phase_time = self.settling_drift = 0.0

    def forward_options(self, points, vehicle, params):
        """Arc le plus long vers l'ouverture, avec priorité au braquage utile."""
        full = self.side * vehicle.curvature_limit(self.side)
        options = [
            (factor * full, arc_free(
                points, vehicle, factor * full, self.forward_target, params.safety_margin,
                ds=.02, extra_lateral_margin=params.extra_lateral_margin,
            ))
            for factor in (1., .85, .70, .55)
        ]
        return max(options, key=lambda arc: arc[1])

    def stop(self, reason, rear_free=0.0):
        self.reason, self.phase = reason, 'BACKUP_BLOCKED'
        return RecoveryCommand(self.phase, reason, rear_free=rear_free)

    def step(self, points, vehicle, params, odom_pose, dt, map_room, rear_observation=None,
             forward_allowed=True):
        if self.phase == 'BACKUP_BLOCKED':
            return RecoveryCommand(self.phase, self.reason)
        if odom_pose is None or self.previous is None or map_room is None:
            return self.stop('BACKUP_NEEDS_POSE_AND_MAP')
        x, y, yaw = self.previous
        dx, dy = odom_pose[0] - x, odom_pose[1] - y
        self.previous = odom_pose
        movement = math.hypot(dx, dy)
        if movement > .10 or abs(math.remainder(odom_pose[2] - yaw, math.tau)) > .2:
            return self.stop('BACKUP_ODOM_JUMP')
        self.phase_time += dt
        self._prune_arrival(dt)
        if self.phase == 'BACKUP_WAIT' and movement > .004:
            self.phase_time = 0.0
            self.settling_drift += movement
            if self.settling_drift >= self.settling_max_drift:
                return self.stop('BACKUP_FAILED_TO_SETTLE')

        if self.phase == 'BACKUP' or self.interrupted_reversing:
            backwards = -(dx * math.cos(yaw) + dy * math.sin(yaw))
            if backwards < -.01:
                return self.stop('BACKUP_WRONG_DIRECTION')
            if backwards > 0.:
                self.distance += movement
            if self.phase == 'BACKUP':
                self.progress_time += dt
                self.progress_distance += backwards
                if self.progress_distance >= self.progress_min_distance:
                    self.progress_time = self.progress_distance = 0.0
                elif self.progress_time >= self.progress_timeout:
                    return self.stop('BACKUP_NO_ODOM_PROGRESS')

        reached_limit = self.distance >= self.max_distance
        if self.phase == 'BACKUP':
            if reached_limit:
                self.interrupt()
                return RecoveryCommand(self.phase, 'BACKUP_RECHECK_LIMIT')
            if self.distance - self.step_start >= self.step_distance:
                self.interrupt()
                return RecoveryCommand(self.phase, 'BACKUP_RECHECK')
        if self.phase == 'BACKUP_WAIT' and self.phase_time < self.stop_time:
            return RecoveryCommand(self.phase, 'BACKUP_SETTLING')

        def reverse_room(curvature):
            return min(map_room(curvature), arc_free(
                points, vehicle, curvature, .22, params.maneuver_margin, reverse=True, ds=.02,
                rear_observation=rear_observation,
                extra_lateral_margin=params.extra_lateral_margin,
            ))

        def reverse_options():
            # Le contre-braquage aide la sortie. Si le robot arrivait en
            # courbe, vérifier aussi un recul qui suit cette courbe.
            countersteer = -.65 * self.side * vehicle.curvature_limit(-self.side)
            curved_room = reverse_room(countersteer)
            straight_room = reverse_room(0.0)
            prefer_countersteer = (
                curved_room >= self.normal_speed_clearance
                or (curved_room >= self.rear_required and curved_room >= straight_room)
            )
            options = ([(countersteer, curved_room), (0.0, straight_room)] if prefer_countersteer
                       else [(0.0, straight_room), (countersteer, curved_room)])
            arrival = self.arrival_curvature
            if arrival is not None and abs(arrival) >= .15:
                limit = vehicle.curvature_limit(arrival)
                for kappa in (math.copysign(min(abs(arrival), limit), arrival),
                              math.copysign(.65 * limit, arrival)):
                    if all(abs(kappa - candidate) > .03 for candidate, _ in options):
                        options.append((kappa, reverse_room(kappa)))
            return options

        if self.phase == 'BACKUP_WAIT':
            forward, front_room = self.forward_options(points, vehicle, params)
            if self.retry_curvature is None:
                options = reverse_options()
                curvature, room = options[0]
                for candidate, available in options[2:]:
                    if available >= self.rear_required and available > room:
                        curvature, room = candidate, available
                rear_available = max(available for _, available in options)
            else:
                curvature = self.retry_curvature
                rear_available = reverse_room(curvature)
            if forward_allowed and (front_room >= self.forward_target
                    or (front_room >= self.forward_required and (reached_limit or rear_available < self.rear_required))):
                self.phase = None
                self.departure = odom_pose[:2]
                self.departure_curvature = forward
                return RecoveryCommand('BACKUP_RESUME', 'BACKUP_FOUND_FORWARD_ARC', curvature=forward,
                                       forward_free=front_room)
            if reached_limit:
                return self.stop('BACKUP_DISTANCE_LIMIT')
            self.reverse_curvature = curvature
            self.interrupted_reversing = False
            self.progress_time = self.progress_distance = 0.0
            self.phase, self.phase_time, self.step_start = 'BACKUP', 0.0, self.distance
        room = reverse_room(self.reverse_curvature)
        if room < self.rear_required:
            if self.retry_curvature is None:
                options = [(k, free) for k, free in reverse_options()
                           if abs(k - self.reverse_curvature) > .03 and free >= self.rear_required]
                if options:
                    self.retry_curvature, available = max(options, key=lambda arc: arc[1])
                    self.interrupt()
                    reason = ('BACKUP_RECHECK_STRAIGHT' if self.retry_curvature == 0.0
                              else 'BACKUP_RECHECK_CURVED')
                    return RecoveryCommand('BACKUP_WAIT', reason, rear_free=available)
            return self.stop('BACKUP_REAR_UNVERIFIED', rear_free=room)
        speed = self.speed_for_clearance(room)
        return RecoveryCommand('BACKUP', 'BACKUP_CLEAR', -speed, self.reverse_curvature, room)
