"""Navigation locale:passages traversables -> θ_cible -> (v, ω), plus gestion des impasses.

Ce module ne dépend pas de ROS:il est testé tel quel par le simulateur 2D (tests/).
"""

from dataclasses import dataclass, field
import math
import numpy as np

from .geometry import analyse_strips, arc_free, arc_margin, front_clearance, rear_clearance
from .control import SpeedController, clamp
from .recovery import RearMapObservation, ReverseRecovery
from .lap_guard import directional_speed, forward_stop_distance

DRIVE, STOPPING, TURN_REVERSE, TURN_FORWARD, STOPPED = (
    'DRIVE',
    'STOPPING',
    'TURN_REVERSE',
    'TURN_FORWARD',
    'STOPPED',
)


@dataclass
class Passage:
    lo: float  # bornes angulaires (rad, repère robot)
    hi: float
    direction: float  # meilleure direction dans le passage
    depth: float  # dégagement libre sur la profondeur observable
    width: float  # largeur disponible estimée
    distance: float  # distance de l'entrée du passage (bord d'obstacle le plus proche)
    side_min: float  # plus petite distance latérale à la bande du robot
    risk: float  # 0 = sûr, 1 = collision probable
    unknown: float  # fraction de cases inconnues sur la carte SLAM
    deadend: float  # 0..1 proximité d'une impasse connue
    score: float
    feasible: bool = True


@dataclass
class NavOutput:
    v: float
    omega: float
    theta: float
    state: str
    passages: list = field(default_factory=list)
    selected: Passage = None
    narrow: bool = False
    info: dict = field(default_factory=dict)


class LocalNavigator:
    def __init__(self, vehicle, params, deadends=None):
        self.veh, self.p = vehicle, params
        self.ctrl = SpeedController(vehicle, params)
        self.deadends = deadends
        self.theta = 0.0  # θ_cible filtré
        self.state = DRIVE
        self.timer = 0.0
        self.turn_yaw = 0.0  # cap intégré pendant le demi-tour
        self.turn_side = 1.0
        self.cycles = 0
        self.prev_sel = None
        self.stall = 0.0
        self.narrow_hold = 0.0
        self.moved = 0.0
        self.last_kappa = 0.0  # dernière courbure suivie (côté du virage en cours)
        self.phase_dist, self.rev_dist = 0.0, 1.0
        self.pose = self.gridmap = None
        self.rev_delta = None  # braquage de la phase de recul en cours
        self.recovery_odom_pose = None
        self.straight_rev = self.straight_tried = False
        self.turn_commit = None
        self.recovery = ReverseRecovery()

    # ------------------------------------------------------------------ passages
    def find_passages(self, strips, pose=None, gridmap=None):
        p, veh = self.p, self.veh
        H = strips.headings
        depth = strips.depth.copy()
        unknown = np.zeros_like(depth)
        dead = np.zeros_like(depth)
        if pose is not None:
            x, y, yaw = pose
            fx, fy = x + veh.wheelbase * 0.5 * math.cos(yaw), y + veh.wheelbase * 0.5 * math.sin(
                yaw
            )
            reach = np.minimum(depth, p.lookahead_cap)
            if gridmap is not None:
                occ, unknown = gridmap.rays_stats(fx, fy, yaw + H, reach)
                depth = np.minimum(depth, occ)  # obstacle connu sur la carte
            if self.deadends is not None and self.deadends.points:
                ex, ey = fx + reach * np.cos(yaw + H), fy + reach * np.sin(yaw + H)
                dead = np.array([self.deadends.penalty(a, b) for a, b in zip(ex, ey)])

        kappa_needed = (
            2.0 * np.abs(np.sin(H)) / np.maximum(np.minimum(depth, p.lookahead_cap), 1e-3)
        )
        kappa_lim = np.where(H >= 0, veh.curvature_limit(1), veh.curvature_limit(-1))
        free = (depth >= p.min_passage_depth) & (kappa_needed <= kappa_lim)

        side_min = np.minimum(strips.left_min, strips.right_min)
        span = p.heading_span
        score = (
            p.w_depth * np.minimum(depth, p.lookahead_cap) / p.lookahead_cap
            + p.w_side * np.minimum(side_min, p.side_cap) / p.side_cap
            - p.w_forward * np.abs(H) / span
            - p.w_stability * np.abs(H - self.theta) / span
            - p.w_unknown * unknown
            - p.w_deadend * dead
        )

        passages = []
        dcap = np.minimum(depth, p.lookahead_cap * 1.6)
        n = H.size
        for i, j in _free_runs(free):
            for a, b in _split_run(dcap, i, j):  # une vallée de profondeur sépare 2 passages
                seg = dcap[a:b + 1]
                core = np.nonzero(seg >= 0.8 * seg.max())[0]  # partie profonde du passage
                k = a + int(core[np.argmax(score[a:b + 1][core])])
                border = [depth[m] for m in (a - 1, b + 1) if 0 <= m < n]
                width = float(
                    strips.left_min[k] + strips.right_min[k]
                )  # largeur dispo la plus faible devant
                sm = float(side_min[k])
                passages.append(
                    Passage(
                        lo=float(H[a]),
                        hi=float(H[b]),
                        direction=float(H[k]),
                        depth=float(depth[k]),
                        width=width,
                        distance=float(min(border)) if border else 0.0,
                        side_min=sm,
                        risk=float(1.0 - clamp(sm / (3 * p.safety_margin), 0.0, 1.0)),
                        unknown=float(unknown[k]),
                        deadend=float(dead[k]),
                        score=float(score[k]),
                    )
                )
        return passages

    def select(self, passages):
        if not passages:
            return None
        best = max(passages, key=lambda q: q.score)
        if self.prev_sel is not None:
            for q in passages:  # hystérésis:on garde le passage courant s'il reste bon
                if (
                    q.lo - 0.05 <= self.prev_sel <= q.hi + 0.05
                    and q.score >= best.score - self.p.switch_margin
                ):
                    return q
        return best

    # ------------------------------------------------------------------ boucle
    def step(self, points, dt, pose=None, gridmap=None, speed_factor=1.0, odom_pose=None,
             recovery_map_fresh=False, measured_speed=0.0):
        p, veh = self.p, self.veh
        strips = analyse_strips(points, veh, p)
        passages = self.find_passages(strips, pose, gridmap)
        fc = front_clearance(points, veh, p)
        rc = rear_clearance(points, veh)
        mid = int(np.argmin(np.abs(strips.headings)))
        info = {
            'safety_margin': p.safety_margin,
            'maneuver_margin': p.maneuver_margin,
            'extra_lateral_margin': p.extra_lateral_margin,
            'lateral_margin': p.safety_margin + p.extra_lateral_margin,
            'front_clear': fc,
            'rear_clear': rc,
            'left_space': float(strips.left[mid]),
            'right_space': float(strips.right[mid]),
        }
        effective_margin, limiting_point = arc_margin(points, veh, p.arc_horizon, p.safety_margin)
        info.update(effective_margin=effective_margin, margin_limiting_point=limiting_point)
        # direction ouverte vers l'avant (±60°) : pas celle d'où l'on vient
        deep = (strips.depth >= p.min_passage_depth) & (np.abs(strips.headings) <= math.radians(60))
        if deep.any():  # direction la plus profonde, même si elle demande trop de braquage
            k = int(np.argmax(np.where(deep, strips.depth, -1.0)))
            info['open_dir'] = float(strips.headings[k])
        # Pour choisir le côté d'une manœuvre : direction la plus profonde sur TOUTE la plage
        # analysée (±heading_span). Une ouverture à 90° (coin) échappait à la fenêtre de ±60°.
        wide = strips.depth >= p.min_passage_depth
        if wide.any():
            k = int(np.argmax(np.where(wide, strips.depth, -1.0)))
            info['turn_dir'] = float(strips.headings[k])
        # côté le plus profond, même sous le seuil de passage : on l'anticipe avant le coin
        side_ok = np.abs(strips.headings) >= p.wall_turn_min_dir
        if side_ok.any():
            k = int(np.argmax(np.where(side_ok, strips.depth, -1.0)))
            info['side_dir'] = float(strips.headings[k])
        self.points = points
        self.pose, self.gridmap = pose, gridmap

        def recover(blocked=None, update_arrival=True):
            return self._recovery_command(
                points, fc, strips, info, dt, odom_pose, recovery_map_fresh,
                blocked=blocked, measured_speed=measured_speed, update_arrival=update_arrival,
            )

        def recover_if_stopped(speed, free):
            if not p.reverse_recovery_enabled or getattr(points, 'observation', None) is None:
                return None
            _, decision = directional_speed(speed, measured_speed, fc)
            if decision == 'front_blocked':
                backup = recover('FRONT_GUARD', update_arrival=False)
                if backup is not None:
                    return backup
                self.ctrl.reset()
                self.state = DRIVE
                info['reason'] = 'FRONT_GUARD'
                return NavOutput(0., 0., self.theta, DRIVE, info=info)
            if free < p.emergency_distance:
                return recover('FORWARD_ARC_BLOCKED', update_arrival=False)
            return None

        _, current_gate = directional_speed(self.ctrl.v, measured_speed, fc)
        backup = recover('FRONT_GUARD' if current_gate == 'front_blocked' else None)
        if backup is not None:
            return backup

        if self.state in (TURN_REVERSE, TURN_FORWARD):
            return self._turnaround(points, passages, fc, rc, dt, info)

        sel = self.select(passages)
        if sel is None and self.state in (DRIVE, STOPPING) and self.stall == 0.0:
            # aucun passage détecté (ex. mur dans la marge au milieu d'un virage serré) mais
            # un arc reste libre : on le suit lentement vers la direction la plus ouverte
            aim = info.get('turn_dir', info.get('open_dir', self.theta))
            kappa, free = self._choose_arc(points, aim)
            k_lock, f_lock = self._full_lock_arc(points, info, free)
            if k_lock is not None:
                kappa, free = k_lock, f_lock  # braquage max vers la voie profonde
            kappa, free = self._continue_turn(points, kappa, free, info, odom_pose)
            if free >= 0.35 or k_lock is not None:
                self.theta += clamp(aim - self.theta, -p.theta_rate * dt, p.theta_rate * dt)
                v, omega, kappa = self.ctrl.compute(
                    self.theta, free, free, True, dt, speed_factor, kappa=kappa
                )
                backup = recover_if_stopped(v, free)
                if backup is not None:
                    return backup
                self.state, self.timer = DRIVE, 0.0
                self.stall = self.stall + dt if v < 1e-3 else 0.0
                self.last_kappa = kappa
                info.update(kappa=kappa, arc_free=free, mode='arc')
                return NavOutput(v, omega, self.theta, self.state, passages, None, True, info)
            backup = recover_if_stopped(0., free)
            if backup is not None:
                return backup
        if sel is None or self.state == STOPPED:
            return self._no_passage(passages, fc, rc, dt, pose, info)

        # θ brut = direction du passage + recentrage progressif (zone morte anti-oscillation)
        k = int(np.argmin(np.abs(strips.headings - sel.direction)))
        e = (strips.left[k] - strips.right[k]) / 2.0
        e = math.copysign(max(0.0, abs(e) - p.centering_deadband), e)
        raw = sel.direction + math.atan(p.centering_gain * e)
        raw = clamp(raw, sel.lo, sel.hi)
        dtheta = clamp(p.theta_alpha * (raw - self.theta), -p.theta_rate * dt, p.theta_rate * dt)
        self.theta += dtheta
        self.prev_sel = sel.direction

        # Le LiDAR est à l'avant:on garde la vitesse réduite jusqu'à ce que l'arrière soit sorti
        if sel.width < p.narrow_width:
            self.narrow_hold = self.veh.length + 0.1
        narrow = self.narrow_hold > 0.0
        self.narrow_hold = max(0.0, self.narrow_hold - self.ctrl.v * dt)
        kappa, free = self._choose_arc(points)
        k_lock, f_lock = self._full_lock_arc(points, info, free)
        if k_lock is not None:
            kappa, free = k_lock, f_lock
            info['mode'] = 'full_lock'
            if getattr(points, 'forward_observation', None) is not None:
                target = info.get('turn_dir', info.get('side_dir', self.theta))
                self.theta += clamp(target - self.theta, -p.theta_rate * dt, p.theta_rate * dt)
        kappa, free = self._continue_turn(points, kappa, free, info, odom_pose)
        v, omega, kappa = self.ctrl.compute(
            self.theta, sel.depth, free, narrow, dt, speed_factor, kappa=kappa
        )
        backup = recover_if_stopped(v, free)
        if backup is not None:
            return backup
        self.last_kappa = kappa
        self.state = DRIVE
        self.moved += v * dt
        if self.moved > 1.0:
            self.cycles = 0  # on a vraiment repris la route
        self.stall = self.stall + dt if v < 1e-3 else 0.0
        if self.stall > self.p.stop_before_turnaround:
            # bloqué malgré un passage apparent (ex. trop serré pour braquer):impasse
            self.stall, self.state, self.timer = 0.0, STOPPING, self.p.stop_before_turnaround
            return self._no_passage(passages, fc, rc, dt, pose, info)
        info.update(raw_theta=raw, kappa=kappa, lateral_error=e, arc_free=free,
                    reason='ARC_LIMIT' if free < p.arc_horizon else 'CLEAR')
        return NavOutput(v, omega, self.theta, self.state, passages, sel, narrow, info)

    def _recovery_command(self, points, front, strips, info, dt, odom_pose, map_fresh, *,
                          blocked=None, measured_speed=0.0, update_arrival=True):
        if not self.p.reverse_recovery_enabled or getattr(points, 'observation', None) is None:
            return None
        maneuver = self.recovery
        self.recovery_odom_pose = odom_pose
        maneuver.reset_if_progressed(odom_pose)
        map_room = self._reverse_map_room if map_fresh and self.gridmap is not None and self.pose is not None else None
        # Après un recul, le nez peut être dégagé alors que le coin opposé
        # balaie encore la même ombre. Garder la preuve cartographique jusqu'à
        # la reprise mesurée ; les impacts du scan restent dans arc_free.
        if map_room is not None and (maneuver.phase == 'BACKUP_WAIT' or maneuver.departure is not None):
            points.forward_observation = RearMapObservation(
                points.observation, self.gridmap, self.pose, points.forward_observation)
        forward_allowed = front >= forward_stop_distance(max(self.p.v_narrow, measured_speed))
        if maneuver.phase is None:
            if update_arrival:
                maneuver.observe_arrival(odom_pose, dt)
            side = info.get('turn_dir', 0.)
            if abs(side) < math.radians(30):
                # La bande la plus profonde peut courir en diagonale devant
                # un mur ; vérifier aussi l'ouverture réellement latérale.
                side = info.get('side_dir', 0.)
            if blocked is None:
                if not (.0 < front <= .23 and abs(side) >= math.radians(30)):
                    return None
                directions = abs(strips.headings - side) < self.p.heading_step
                if not np.any(directions) or np.max(strips.depth[directions]) < .5:
                    return None
                kappa = math.copysign(self.veh.curvature_limit(side), side)
                room = arc_free(
                    points, self.veh, kappa, maneuver.forward_required, self.p.safety_margin,
                    extra_lateral_margin=self.p.extra_lateral_margin,
                )
                if room >= maneuver.forward_required and forward_allowed:
                    return None
            if odom_pose is None or map_room is None:
                info['recovery_inhibit'] = 'POSE_OR_MAP_UNAVAILABLE'
                return None
            if not maneuver.start(side or self.last_kappa, odom_pose):
                info['recovery_inhibit'] = 'REARM_PROGRESS_REQUIRED'
                return None
            maneuver.trigger = blocked or 'APPROACH_TURN'

        rear_observation = (
            RearMapObservation(points.observation, self.gridmap, self.pose,
                               traversed=self._recently_traversed)
            if map_room is not None else None
        )
        outcome = maneuver.step(points, self.veh, self.p, odom_pose, dt, map_room, rear_observation,
                                forward_allowed=forward_allowed)
        self.ctrl.reset()
        if outcome.state == 'BACKUP_RESUME':
            self.theta = math.copysign(max(abs(self.theta), math.radians(20)), outcome.curvature)
            self.last_kappa = outcome.curvature
            self.turn_commit = (maneuver.side, *odom_pose)
        else:
            self.turn_commit = None
        info.update(reason=outcome.reason, recovery_trigger=maneuver.trigger,
                    backup_rear_free=outcome.rear_free,
                    backup_forward_free=outcome.forward_free, backup_distance=maneuver.distance,
                    kappa=outcome.curvature)
        return NavOutput(outcome.speed, outcome.speed * outcome.curvature, self.theta, outcome.state, info=info)

    def _continue_turn(self, points, curvature, free, info, odom_pose):
        """Évite de redresser au milieu d'un virage dont la suite reste observée."""
        if odom_pose is None or getattr(points, 'observation', None) is None:
            self.turn_commit = None
            return curvature, free
        p, veh = self.p, self.veh
        x, y, yaw = odom_pose
        front = info['front_clear']
        departure = self.recovery.departure
        target = self.recovery.departure_curvature
        if (departure is not None and target is not None
                and math.dist((x, y), departure) < .12):
            # Après le recul, reprendre sur l'arc déjà choisi tant qu'il
            # laisse assez d'espace sur le nouveau scan.
            room = arc_free(
                points, veh, target, p.arc_horizon, p.safety_margin,
                extra_lateral_margin=p.extra_lateral_margin,
            )
            if room >= .20:
                info['mode'] = 'recovery_departure'
                return target, room
            self.recovery.departure_curvature = None
        if self.turn_commit is None:
            side = math.copysign(1., curvature)
            limit = veh.curvature_limit(side)
            opening = info.get('turn_dir', 0.)
            if (abs(curvature) >= .72 * limit and side * opening > math.radians(15)
                    and front < 1 / limit + veh.front_overhang and free >= .40):
                self.turn_commit = (side, x, y, yaw)
        if self.turn_commit is None:
            return curvature, free
        side, entry_x, entry_y, entry_yaw = self.turn_commit
        signed_turn = side * math.remainder(yaw - entry_yaw, math.tau)
        if (signed_turn >= math.radians(65) or signed_turn < -math.radians(15)
                or math.hypot(x-entry_x, y-entry_y) > 1.0 or front > 1.1):
            self.turn_commit = None
            return curvature, free
        target = side * veh.curvature_limit(side)
        if side * curvature >= abs(target) * .85:
            return curvature, free
        room = arc_free(points, veh, target, p.arc_horizon, p.safety_margin,
                        extra_lateral_margin=p.extra_lateral_margin)
        if room >= .32 and room + .15 >= free:
            info['mode'] = 'continue_turn'
            return target, room
        return curvature, free

    def _full_lock_arc(self, points, info, free_now):
        """Mur devant qui approche alors que la voie la plus profonde (±100°) est sur le côté :
        braquage maximal de ce côté plutôt que s'arrêter puis manœuvrer.
        Renvoie (courbure, dégagement) ou (None, None) si ce n'est pas le cas ou pas plus sûr."""
        p, veh = self.p, self.veh
        td = info.get('turn_dir')
        if td is None or abs(td) < p.wall_turn_min_dir:
            td = info.get('side_dir')
        if td is None:
            return None, None
        side = 1.0 if td > 0 else -1.0
        k = side * veh.curvature_limit(side)
        # Sur un scan réel, engager le virage pendant l'approche lorsque
        # l'arc est vérifié et que le rayon impose de commencer plus tôt.
        approach = p.wall_turn_dist
        if getattr(points, 'forward_observation', None) is not None:
            approach = max(approach, 1 / abs(k) + veh.front_overhang)
        if info.get('front_clear', 10.0) > approach:
            return None, None
        f = arc_free(points, veh, k, p.arc_horizon, p.safety_margin,
                     extra_lateral_margin=p.extra_lateral_margin)
        if f >= p.escape_min_free and f > free_now + 0.05:
            return float(k), float(f)
        return None, None

    def _choose_arc(self, points, theta=None):
        """Courbure voulue (pure pursuit sur θ) si l'empreinte passe le long de l'arc ; sinon
        la courbure atteignable qui avance le plus loin, au plus près de celle voulue."""
        p, veh = self.p, self.veh
        kd = self.ctrl.kappa_for(self.theta if theta is None else theta)
        free = arc_free(points, veh, kd, p.arc_horizon, p.safety_margin,
                        extra_lateral_margin=p.extra_lateral_margin)
        if getattr(points, 'observation', None) is not None:
            return self._choose_observed_arc(points, kd, free)
        if free >= p.arc_horizon:
            return kd, free
        best = (free - p.arc_w_dev * 0.0, kd, free)
        for kc in np.linspace(-veh.curvature_limit(-1), veh.curvature_limit(1), 15):
            fc = arc_free(points, veh, kc, p.arc_horizon, p.safety_margin,
                          extra_lateral_margin=p.extra_lateral_margin)
            sc = fc - p.arc_w_dev * abs(kc - kd)
            if sc > best[0] + 0.02:
                best = (sc, float(kc), fc)
        return best[1], best[2]

    def _choose_observed_arc(self, points, desired, desired_free):
        """Priorité au trajet vérifié, avec préférence pour le cap actuel à dégagement proche."""
        p, veh = self.p, self.veh
        left, right = veh.curvature_limit(1), veh.curvature_limit(-1)
        scale = max(left, right)

        preferred_horizon = min(.42, p.arc_horizon)
        preferred_weight = .65 if p.arc_preferred_lateral_margin > 0. else 0.

        def rank(curvature, free):
            # La zone douce laisse le recentrage corriger un petit écart.
            turning = max(0., abs(curvature) / scale - .22)
            return free - .23 * turning - .045 * abs(curvature - desired) / scale

        def preferred_room(curvature, free):
            horizon = min(preferred_horizon, free)
            if preferred_weight == 0. or horizon < .03:
                return 0.
            return arc_free(
                points, veh, curvature, horizon, p.safety_margin,
                extra_lateral_margin=p.extra_lateral_margin + p.arc_preferred_lateral_margin,
            )

        desired_room = preferred_room(desired, desired_free)
        if (desired_free >= p.arc_horizon and abs(desired) <= .22 * scale
                and (preferred_weight == 0. or desired_room >= preferred_horizon)):
            return desired, desired_free
        best = (rank(desired, desired_free) + preferred_weight * desired_room, desired, desired_free)
        candidates = [0., clamp(self.last_kappa, -right, left), *np.linspace(-right, left, 15)]
        for candidate in candidates:
            candidate = float(candidate)
            free = arc_free(points, veh, candidate, p.arc_horizon, p.safety_margin,
                            extra_lateral_margin=p.extra_lateral_margin)
            score = rank(candidate, free)
            # Éviter un deuxième balayage si l'arc ne peut pas améliorer le score.
            if score + preferred_weight * min(preferred_horizon, free) <= best[0] + .005:
                continue
            score += preferred_weight * preferred_room(candidate, free)
            if score > best[0] + .005:
                best = (score, candidate, free)
        return best[1], best[2]

    # ------------------------------------------------------------------ cas dégradés
    def _no_passage(self, passages, fc, rc, dt, pose, info):
        """Obstacle frontal sans alternative, ou impasse:arrêt puis demi-tour si possible."""
        info['reason'] = 'NO_TRAVERSABLE_PASSAGE'
        self.turn_commit = None
        v, omega, _ = self.ctrl.compute(self.theta, 0.0, fc, False, dt)
        if self.state == DRIVE:
            self.state, self.timer = STOPPING, 0.0
        if v < 1e-3:
            self.ctrl.v = 0.0
            self.timer += dt
            if self.state == STOPPING and self.timer >= self.p.stop_before_turnaround:
                if pose is not None and self.deadends is not None:
                    x, y, yaw = pose
                    self.deadends.add(x + 0.5 * math.cos(yaw), y + 0.5 * math.sin(yaw))
                measured_recovery = (
                    self.p.reverse_recovery_enabled
                    and getattr(getattr(self, 'points', None), 'observation', None) is not None
                )
                if (not measured_recovery and rc > self.p.rear_clearance_min
                        and self.cycles < self.p.turnaround_max_cycles):
                    self._start_turn(info)
                else:
                    self.state = STOPPED
        if self.state == STOPPED:
            self.timer += dt
            # on retente seulement si un passage dégagé réapparaît (obstacle enlevé)
            if (
                passages
                and max(q.depth for q in passages) > 2 * self.p.min_passage_depth
                and fc > self.p.stop_distance
            ):
                self.state = DRIVE
        return NavOutput(v, omega, self.theta, self.state, passages, None, False, info)

    def _start_turn(self, info):
        self.moved = 0.0
        self.rev_delta = None
        # côté le plus dégagé:on fera tourner le nez de ce côté
        if abs(info.get('turn_dir', 0.0)) > 0.1:
            # un passage profond existe mais demande plus de braquage : on manœuvre vers lui
            self.turn_side = math.copysign(1.0, info['turn_dir'])
        elif abs(self.last_kappa) > 0.3:
            # bloqué en plein virage : on continue de tourner du même côté
            self.turn_side = math.copysign(1.0, self.last_kappa)
        else:  # vraie impasse : demi-tour du côté le plus dégagé
            self.turn_side = (
                1.0 if info.get('left_space', 0.0) >= info.get('right_space', 0.0) else -1.0
            )
        self.state, self.timer, self.turn_yaw = TURN_REVERSE, 0.0, 0.0
        self.cycles += 1
        self.phase_dist = 0.0  # trajet de la phase de manœuvre en cours
        self.rev_dist = 1.0  # trajet de la dernière marche arrière
        self.straight_rev = False  # marche arrière roues droites (dégagement d'un coincement)
        self.straight_tried = False

    def _can_resume(self, points, passages):
        """Fin de manœuvre : un passage hors impasse dont l'arc est libre sur arc_horizon."""
        if abs(self.turn_yaw) < math.radians(10):
            return False
        for q in passages:
            if q.deadend < 0.5 and abs(q.direction) < math.radians(60):
                k = self.ctrl.kappa_for(q.direction)
                need = min(self.p.arc_horizon, self.p.resume_min_free)
                if arc_free(points, self.veh, k, self.p.arc_horizon, self.p.safety_margin,
                            extra_lateral_margin=self.p.extra_lateral_margin) >= need:
                    self.theta = q.direction
                    return True
        return False

    def _pick_reverse_delta(self, points):
        """Braquage de la marche arrière. Par défaut : opposé au côté du virage (manœuvre en
        plusieurs fois). S'il laisse trop peu de recul (murs proches, arrière aveugle), on recule
        sur le braquage le plus dégagé, typiquement en retraçant l'arrivée, pour se redonner de la place."""
        p, veh = self.p, self.veh
        planned = -self.turn_side * veh.steer_limit(-self.turn_side)

        def room(delta):
            k = math.tan(delta) / veh.wheelbase
            scan = arc_free(points, veh, k, 0.3, p.maneuver_margin, reverse=True,
                            extra_lateral_margin=p.extra_lateral_margin)
            return min(scan, self._reverse_map_room(k), 0.3)

        r0 = room(planned)
        if r0 >= p.reverse_retrace_min:
            return planned
        best, rb = planned, r0
        for side in (1.0, -1.0):
            for f in (1.0, 0.5):
                d = side * f * veh.steer_limit(side)
                r = room(d)
                if r > rb + 0.02:
                    best, rb = d, r
        if room(0.0) > rb + 0.02:
            best, rb = 0.0, room(0.0)
        return best if rb >= max(2 * r0, p.maneuver_clearance + 0.02) else planned

    def _reverse_map_room(self, kappa):
        """Recul autorisé par la carte : uniquement sur des cases déjà vues libres.

        Le LiDAR ne voit pas derrière la voiture (carrosserie) : sans carte ni pose, pas de recul.
        """
        p, veh = self.p, self.veh
        if not p.reverse_needs_map:
            return 10.0
        if self.gridmap is None or self.pose is None:
            return 0.0
        # Seul l'arrière est aveugle (~60° masqués par la carrosserie) : les côtés sont vus en direct
        # par le LiDAR et déjà vérifiés sur le scan (arc_free). On ne contrôle donc sur la carte que le
        # bord arrière ; une marge latérale y heurtait le mur flou (cases de 2,5 cm, LiDAR ±3 cm).
        hw = veh.width / 2
        xr = -veh.rear_overhang - p.reverse_map_margin
        pts = [(xr, v) for v in np.linspace(-hw, hw, 5)]
        return self.gridmap.reverse_free_distance(
            self.pose, kappa, 0.3, pts, traversed=self._recently_traversed
        )

    def _recently_traversed(self, xy):
        if self.recovery_odom_pose is None:
            return np.zeros(len(xy), dtype=bool)
        return self.recovery.traversed(xy, self.veh, self.pose, self.recovery_odom_pose)

    def _turnaround(self, points, passages, fc, rc, dt, info):
        """Demi-tour en plusieurs manœuvres (voiture Ackermann:pas de rotation sur place)."""
        p, veh = self.p, self.veh
        self.timer += dt
        if self.state == TURN_REVERSE:
            if self.straight_rev:  # coincé dans les deux sens : on recule roues droites
                v, delta = -p.reverse_speed, 0.0
                blocked = self.phase_dist >= p.straight_reverse_dist
            else:
                if self.rev_delta is None:  # début de phase : choix du braquage de recul
                    self.rev_delta = self._pick_reverse_delta(points)
                v, delta = -p.reverse_speed, self.rev_delta
                blocked = abs(delta) > 1e-6 and _corner_blocked(
                    points, veh, rear=True, side=math.copysign(1.0, delta), margin=p.corner_margin
                )
            k_rev = math.tan(delta) / veh.wheelbase
            room = arc_free(points, veh, k_rev, 0.3, p.maneuver_margin, reverse=True,
                            extra_lateral_margin=p.extra_lateral_margin)
            map_room = self._reverse_map_room(k_rev)
            info['reverse_map_room'] = map_room
            if (
                room < p.maneuver_clearance
                or map_room < p.maneuver_clearance
                or self.phase_dist >= p.reverse_max_dist
                or rc < p.rear_clearance_min
                or blocked
                or self.timer > 2.0
                or abs(self.turn_yaw) > math.radians(100)
            ):
                self.state, self.timer = TURN_FORWARD, 0.0
                self.rev_dist, self.phase_dist, self.straight_rev = self.phase_dist, 0.0, False
                self.rev_delta = None
                v = 0.0
        else:
            v, delta = p.reverse_speed * 1.3, self.turn_side * veh.steer_limit(self.turn_side)
            exit_ok = [
                q for q in passages if abs(q.direction) < math.radians(40) and q.deadend < 0.5
            ]
            k_fwd = math.tan(delta) / veh.wheelbase
            room = arc_free(points, veh, k_fwd, 0.3, p.maneuver_margin,
                            extra_lateral_margin=p.extra_lateral_margin)
            if self._can_resume(points, passages):
                self.state = DRIVE
                self.ctrl.reset()
                v = 0.0
            elif abs(self.turn_yaw) > math.radians(150) and exit_ok:
                self.state = DRIVE
                self.theta = 0.0
                self.ctrl.reset()
                v = 0.0
            elif (
                room < p.maneuver_clearance
                or self.timer > 2.5
                or _corner_blocked(
                    points, veh, rear=False, side=self.turn_side, margin=p.corner_margin
                )
            ):
                # Coincé (aucune des deux phases n'a bougé) : un seul essai en reculant roues
                # droites, sans consommer d'essai ; sinon on ne gaspille plus les essais sur place.
                wedged = self.phase_dist < 0.02 and self.rev_dist < 0.02
                if wedged and not self.straight_tried:
                    self.straight_tried = self.straight_rev = True
                    self.state, self.timer = TURN_REVERSE, 0.0
                elif wedged or self.cycles >= p.turnaround_max_cycles:
                    self.state = STOPPED
                else:
                    self.state, self.timer = TURN_REVERSE, 0.0
                    self.cycles += 1
                self.phase_dist = 0.0
                v = 0.0
        omega = v * math.tan(delta) / veh.wheelbase
        self.turn_yaw += omega * dt
        self.phase_dist += abs(v) * dt
        info.update(turn_yaw=self.turn_yaw, cycles=self.cycles)
        return NavOutput(v, omega, self.theta, self.state, passages, None, False, info)


def _free_runs(free):
    runs, i, n = [], 0, free.size
    while i < n:
        if free[i]:
            j = i
            while j + 1 < n and free[j + 1]:
                j += 1
            runs.append((i, j))
            i = j + 1
        else:
            i += 1
    return runs


def _split_run(d, i, j, ratio=0.7):
    """Découpe récursive d'une plage libre au niveau des creux de profondeur marqués."""
    if j - i < 4:
        return [(i, j)]
    m = i + 2 + int(np.argmin(d[i + 2:j - 1]))
    lp, rp = d[i:m].max(), d[m + 1:j + 1].max()
    if d[m] < ratio * min(lp, rp):
        return _split_run(d, i, m - 1, ratio) + _split_run(d, m + 1, j, ratio)
    return [(i, j)]


def _corner_blocked(points, veh, rear, side, margin=0.10):  # margin : NavParams.corner_margin
    """Vrai si un obstacle est trop proche du coin de la voiture qui balaie l'espace."""
    if points.shape[0] == 0:
        return False
    cx = -veh.rear_overhang if rear else veh.front_overhang
    cy = side * veh.width / 2
    d = np.hypot(points[:, 0] - cx, points[:, 1] - cy)
    zone = (points[:, 0] < cx + 0.05) if rear else (points[:, 0] > cx - 0.05)
    return bool(np.any(zone & (d < margin)))
