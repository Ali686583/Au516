"""Jumeau numérique de la voiture AU516 : banc de simulation fidèle à la voiture réelle.

Le simulateur de worlds.py (LiDAR à 360°, pas de carte, braquage symétrique, couloirs d'1 m) ne
montre aucun des défauts vus sur la piste. Ici, le navigateur est alimenté comme par le nœud ROS
`local_navigator` :
  - un pas de navigation par scan (10 Hz), réglages lus dans config/nav.yaml ;
  - LiDAR 720 faisceaux, aveugle à l'arrière (carrosserie), bruit, pertes de retours ;
  - pose = odométrie (cap calculé sur le braquage COMMANDÉ) recalée par SLAM tous les 20 cm / 9° ;
  - carte SLAM construite au fil de l'eau (inconnu / libre / occupé, 2,5 cm), publiée à 1 Hz ;
  - voiture : braquage asymétrique, vitesse quantifiée par le Pico, inertie, retards.
Sans dépendance ROS (numpy seul ; PyYAML pour lire nav.yaml).
"""

import math
import time
from collections import deque
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from .control import clamp, twist_to_ackermann
from .geometry import scan_to_points
from .mapping import DeadEndMemory, GridMap
from .navigator import LocalNavigator
from .params import NavParams, VehicleParams, update_dataclass
from .sim2d import Car

CONFIG = Path(__file__).resolve().parents[2] / 'config' / 'nav.yaml'


def load_config(path=None):
    """(VehicleParams, NavParams) tels qu'utilisés sur la voiture (config/nav.yaml)."""
    import yaml

    with open(path or CONFIG, encoding='utf-8') as f:
        cfg = yaml.safe_load(f)['local_navigator']['ros__parameters']
    veh = update_dataclass(VehicleParams(), cfg.get('vehicle', {}))
    nav = update_dataclass(NavParams(), cfg.get('nav', {}))
    return veh, nav


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


@dataclass
class LidarModel:
    """RPLIDAR C1 monté à l'avant. Valeurs mesurées sur les essais enregistrés (rec_essai*.npz)."""

    n_beams: int = 720
    rate: float = 10.0  # Hz : un pas de navigation par scan
    r_min: float = 0.05
    r_max: float = 8.0
    noise: float = 0.01  # écart-type de la distance (m)
    dropout: float = 0.04  # part des faisceaux sans retour, partout
    # secteurs masqués par la voiture : (début °, fin °, probabilité), 0° = avant, + = gauche
    blind: tuple = ((155.0, 180.0, 1.0), (-180.0, -155.0, 1.0), (-130.0, -120.0, 0.8))
    age: float = 0.05  # s : ancienneté moyenne des mesures quand le navigateur les traite

    def scan(self, world, pose, veh, rng):
        """Renvoie (distances, angle_min, pas angulaire, pose du LiDAR) comme un LaserScan."""
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        lx = x + c * veh.laser_x - s * veh.laser_y
        ly = y + s * veh.laser_x + c * veh.laser_y
        lyaw = yaw + veh.laser_yaw
        r, amin, inc = world.raycast(
            lx, ly, lyaw, n_beams=self.n_beams, r_max=self.r_max, noise=self.noise, rng=rng
        )
        deg = np.degrees(_wrap(amin + inc * np.arange(r.size) + veh.laser_yaw))
        lost = rng.random(r.size) < self.dropout
        u = rng.random(r.size)
        for lo, hi, prob in self.blind:
            lost |= (deg >= lo) & (deg < hi) & (u < prob)
        r = np.where(lost | (r < self.r_min), np.inf, r)
        return r, amin, inc, (lx, ly, lyaw)


@dataclass
class CarModel:
    """Chaîne de commande réelle : /cmd_vel -> pico_bridge (quantification) -> moteurs et servo."""

    k_v: float = 0.015537  # m/s par unité de consigne Pico (π·0,068·100/1375)
    units_min: int = -10
    units_max: int = 50
    dead_units: int = 0  # consignes |unités| < seuil : la voiture ne démarre pas
    gain_fwd: float = 1.25  # vitesse réelle / consigne en marche avant (mesuré ≈ +25 % à 0,22)
    gain_rev: float = 1.0
    tau_v: float = 0.12  # s : constante de temps de la vitesse
    steer_rate: float = 3.0  # rad/s : vitesse du servo
    # Retard pur du servo et constante de temps (identifiés au LiDAR sur les essais du 2026-12-14 :
    # 0,10 s + 3 rad/s + 0,05 s, erreur de lacet 1,6° sur 0,3 s ; sans servo modélisé 2,9°)
    servo_delay: float = 0.10
    steer_tau: float = 0.05
    cmd_delay: float = 0.04  # s entre le scan et l'application de la commande
    yaw_gain: float = 1.0  # courbure réelle / courbure du modèle bicyclette
    substep: float = 0.02  # s : pas d'intégration

    def target_speed(self, v_cmd):
        units = int(round(clamp(v_cmd / self.k_v, self.units_min, self.units_max)))
        if abs(units) < self.dead_units:
            units = 0
        return units * self.k_v * (self.gain_fwd if units > 0 else self.gain_rev)

    @staticmethod
    def sample(rng):
        """Voiture tirée au hasard dans l'incertitude de mesure (essais Monte-Carlo)."""
        return CarModel(
            gain_fwd=float(rng.uniform(1.0, 1.3)),
            gain_rev=float(rng.uniform(0.9, 1.15)),
            tau_v=float(rng.uniform(0.08, 0.2)),
            steer_rate=float(rng.uniform(2.0, 4.0)),
            servo_delay=float(rng.uniform(0.07, 0.13)),
            steer_tau=float(rng.uniform(0.03, 0.08)),
            cmd_delay=float(rng.choice([0.02, 0.04, 0.06])),
            yaw_gain=float(rng.uniform(0.92, 1.03)),
        )


@dataclass
class SlamModel:
    """slam_toolbox tel que réglé dans config/slam_toolbox.yaml."""

    resolution: float = 0.025
    travel: float = 0.2  # minimum_travel_distance : m entre deux recalages
    heading: float = 0.15  # minimum_travel_heading : rad
    publish_period: float = 1.0  # map_update_interval
    sigma_xy: float = 0.015  # erreur de pose après recalage (m)
    sigma_yaw: float = math.radians(0.8)
    odom_scale: float = 1.0  # erreur d'échelle des codeurs
    hit_min: int = 2  # impacts pour qu'une case devienne occupée
    carve_range: float = 4.0  # m : portée utilisée pour libérer les cases


class MapEmulator:
    """Carte d'occupation construite scan après scan : -1 inconnu, 0 libre, 100 occupé."""

    def __init__(self, bounds, slam, margin=0.6):
        self.res = slam.resolution
        self.x0, self.y0 = bounds[0] - margin, bounds[1] - margin
        self.w = int(math.ceil((bounds[2] + margin - self.x0) / self.res))
        self.h = int(math.ceil((bounds[3] + margin - self.y0) / self.res))
        self.free = np.zeros((self.h, self.w), dtype=bool)
        self.hits = np.zeros((self.h, self.w), dtype=np.int32)
        self.slam = slam

    def _cells(self, px, py):
        i = np.floor((px - self.x0) / self.res).astype(int)
        j = np.floor((py - self.y0) / self.res).astype(int)
        ok = (i >= 0) & (i < self.w) & (j >= 0) & (j < self.h)
        return i[ok], j[ok]

    def integrate(self, laser_pose, ranges, angle_min, angle_inc):
        lx, ly, lyaw = laser_pose
        ok = np.isfinite(ranges)
        r = ranges[ok]
        ang = lyaw + angle_min + angle_inc * np.nonzero(ok)[0]
        if r.size == 0:
            return
        ca, sa = np.cos(ang), np.sin(ang)
        t = np.arange(0.0, self.slam.carve_range, self.res / 2)[:, None]
        keep = t < (r[None, :] - 1.5 * self.res)
        i, j = self._cells((lx + t * ca[None, :])[keep], (ly + t * sa[None, :])[keep])
        self.free[j, i] = True
        i, j = self._cells(lx + r * ca, ly + r * sa)
        np.add.at(self.hits, (j, i), 1)

    def snapshot(self):
        grid = np.full((self.h, self.w), -1, dtype=np.int16)
        grid[self.free] = 0
        grid[self.hits >= self.slam.hit_min] = 100
        return GridMap(grid.ravel(), self.w, self.h, self.res, self.x0, self.y0)


class PoseEstimator:
    """Pose vue par le navigateur : odométrie de pico_bridge (cap = modèle bicyclette sur le
    braquage commandé), recalée par SLAM quand la voiture a assez bougé."""

    def __init__(self, veh, slam, pose):
        self.veh, self.slam = veh, slam
        self.x, self.y, self.yaw = pose
        self.ref = pose

    @property
    def pose(self):
        return (self.x, self.y, self.yaw)

    def predict(self, v_true, delta_cmd, h):
        v = v_true * self.slam.odom_scale
        self.x += v * math.cos(self.yaw) * h
        self.y += v * math.sin(self.yaw) * h
        self.yaw = _wrap(self.yaw + v * math.tan(delta_cmd) / self.veh.wheelbase * h)

    def due(self):
        return (
            math.hypot(self.x - self.ref[0], self.y - self.ref[1]) >= self.slam.travel
            or abs(_wrap(self.yaw - self.ref[2])) >= self.slam.heading
        )

    def correct(self, true_pose, rng):
        """Recalage SLAM : renvoie l'erreur (ex, ey, eyaw) commise sur la pose."""
        e = (
            float(rng.normal(0, self.slam.sigma_xy)),
            float(rng.normal(0, self.slam.sigma_xy)),
            float(rng.normal(0, self.slam.sigma_yaw)),
        )
        self.x, self.y = true_pose[0] + e[0], true_pose[1] + e[1]
        self.yaw = _wrap(true_pose[2] + e[2])
        self.ref = self.pose
        return e


@dataclass
class TwinResult:
    track: str
    outcome: str  # 'ok' (tours bouclés), 'immobile', 'temps' (durée écoulée), 'fin'
    t_end: float
    laps: float
    lap_times: list
    reverses: int  # nombre de marches arrière
    contacts: int  # touches de mur
    contact_time: float
    min_clearance: float  # dégagement réel mini carrosserie <-> mur (m)
    max_idle: float  # plus longue immobilisation (s)
    final_state: str
    stop_cause: str  # règle qui a déclenché le dernier STOPPED (ancien navigateur)
    nav_ms: tuple  # temps de calcul du navigateur par scan : (moyenne, p99, max) en ms
    events: list = field(default_factory=list)  # changements d'état
    hist: dict = field(default_factory=dict)

    @property
    def ok(self):
        return self.outcome == 'ok' and self.contacts == 0


def default_nav(veh, params):
    from .planner import make_navigator  # use_planner choisit le navigateur

    return make_navigator(veh, params, DeadEndMemory(params.deadend_memory_radius))


def run_twin(
    track,
    veh=None,
    params=None,
    *,
    duration=120.0,
    laps=None,
    seed=0,
    lidar=None,
    car=None,
    slam=None,
    make_nav=None,
    idle_timeout=20.0,
    jitter=True,
    use_map=True,
    keep_hist=True,
):
    """Fait rouler le navigateur sur `track` (tracks.Track) dans les conditions de la voiture réelle.

    laps        : nombre de tours visé (arrêt dès qu'il est atteint) ; None = rouler `duration` s.
    make_nav    : fabrique (veh, params) -> navigateur ; défaut = LocalNavigator actuel.
    idle_timeout: s sans avancer de 3 cm avant de déclarer la voiture immobilisée.
    jitter      : départ décalé au hasard (±3 cm, ±3°) selon `seed`.
    """
    if veh is None or params is None:
        v0, p0 = load_config()
        veh, params = veh or v0, params or p0
    lidar, cm, slam = lidar or LidarModel(), car or CarModel(), slam or SlamModel()
    rng = np.random.default_rng(seed)
    world = track.world()
    x, y, yaw = track.start
    if jitter:
        e, a = rng.uniform(-0.03, 0.03), rng.uniform(-1, 1) * math.radians(3)
        x, y, yaw = x - math.sin(yaw) * e, y + math.cos(yaw) * e, yaw + a
    body = Car(veh, x, y, yaw)  # état réel (x, y, yaw, v, delta) + empreinte
    nav = (make_nav or default_nav)(veh, params)
    est = PoseEstimator(veh, slam, (x, y, yaw))
    emu = MapEmulator(track.bounds, slam)
    gm, next_pub, first = None, 0.0, True

    dt, h = 1.0 / lidar.rate, cm.substep
    n_sub = max(1, int(round(dt / h)))
    age_sub = int(round(lidar.age / h))
    trail = deque([(x, y, yaw)] * (age_sub + 1), maxlen=age_sub + 1)  # poses réelles récentes
    cmd_prev = (0.0, 0.0)
    delta_cmd = 0.0
    servo_q = deque([(-1.0, 0.0)])  # (instant d'arrivée au Pico, braquage demandé)

    cx, cy = track.center
    ang_prev, wind, lap_times = math.atan2(y - cy, x - cx), 0.0, []
    sign = -1.0 if track.cw else 1.0
    state, events, stop_cause = getattr(nav, 'state', ''), [], ''
    reverses, was_rev = 0, False
    contacts, contact_time, last_contact = 0, 0.0, -9.0
    min_clear = world.clearance(body.polygon())
    anchor, t_anchor, max_idle = (x, y), 0.0, 0.0
    nav_times = []
    keys = ('t', 'x', 'y', 'yaw', 'v', 'delta', 'v_cmd', 'state', 'clearance', 'ex', 'ey')
    hist = {k: [] for k in keys}
    outcome, t = ('fin' if laps is None else 'temps'), 0.0

    for k in range(int(round(duration / dt))):
        t = k * dt
        ranges, amin, inc, lpose = lidar.scan(world, trail[0], veh, rng)
        true_pose = (body.x, body.y, body.yaw)
        if use_map:
            if first or est.due():
                e = est.correct(true_pose, rng)
                emu.integrate(
                    (lpose[0] + e[0], lpose[1] + e[1], lpose[2] + e[2]), ranges, amin, inc
                )
                first = False
            if t >= next_pub:
                gm, next_pub = emu.snapshot(), next_pub + slam.publish_period
        pts = scan_to_points(ranges, amin, inc, params.lidar_min_range, lidar.r_max, veh)
        t0 = time.perf_counter()
        out = nav.step(pts, dt, pose=est.pose, gridmap=gm if use_map else None)
        nav_times.append(time.perf_counter() - t0)

        if out.state != state:
            if out.state == 'STOPPED':  # ancien navigateur : quelle règle a abandonné ?
                cyc = getattr(nav, 'cycles', 0)
                if state == 'STOPPING':
                    stop_cause = 'abandon sans manoeuvre (essais=%d)' % cyc
                elif cyc >= getattr(params, 'turnaround_max_cycles', 1 << 30):
                    stop_cause = 'essais de manoeuvre epuises (%d)' % cyc
                else:
                    stop_cause = 'coince dans les deux sens (essais=%d)' % cyc
            events.append((round(t, 2), state, out.state, body.x, body.y, body.yaw))
            state = out.state
        is_rev = out.v < -1e-3
        reverses += int(is_rev and not was_rev)
        was_rev = is_rev if abs(out.v) > 1e-3 else was_rev

        _, delta_cmd = twist_to_ackermann(out.v, out.omega, veh, delta_cmd)
        cmd = (out.v, delta_cmd)
        for i in range(n_sub):
            v_cmd, d_cmd = cmd_prev if i * h < cm.cmd_delay else cmd
            T = t + i * h
            if servo_q[-1][1] != d_cmd:
                servo_q.append((T, d_cmd))
            while len(servo_q) > 1 and servo_q[1][0] <= T - cm.servo_delay:
                servo_q.popleft()
            d_srv = servo_q[0][1]  # consigne vue par le servo (retard pur)
            px, py, pyaw = body.x, body.y, body.yaw
            body.v += (cm.target_speed(v_cmd) - body.v) * min(1.0, h / cm.tau_v)
            lim_l, lim_r = veh.steer_limit(1), veh.steer_limit(-1)
            e_srv = clamp(d_srv, -lim_r, lim_l) - body.delta
            if cm.steer_tau > 0:
                e_srv *= min(1.0, h / cm.steer_tau)
            body.delta += clamp(e_srv, -cm.steer_rate * h, cm.steer_rate * h)
            body.x += body.v * math.cos(body.yaw) * h
            body.y += body.v * math.sin(body.yaw) * h
            body.yaw += body.v * math.tan(body.delta) / veh.wheelbase * cm.yaw_gain * h
            if world.collides(body.polygon()):  # mur : la voiture reste bloquée contre lui
                body.x, body.y, body.yaw, body.v = px, py, pyaw, 0.0
                contact_time += h
                if t + i * h - last_contact > 0.5:
                    contacts += 1
                last_contact = t + i * h
            est.predict(body.v, body.delta, h)  # odométrie réelle : braquage effectif (steer_odom)
            trail.append((body.x, body.y, body.yaw))
        cmd_prev = cmd

        clear = world.clearance(body.polygon())
        min_clear = min(min_clear, clear)
        ang = math.atan2(body.y - cy, body.x - cx)
        before = math.floor(sign * wind / (2 * math.pi))
        wind += _wrap(ang - ang_prev)
        ang_prev = ang
        done = sign * wind / (2 * math.pi)
        if math.floor(done) > before and math.floor(done) > len(lap_times):
            lap_times.append(round(t + dt, 1))
        if math.hypot(body.x - anchor[0], body.y - anchor[1]) > 0.03:
            anchor, t_anchor = (body.x, body.y), t + dt
        max_idle = max(max_idle, t + dt - t_anchor)
        if keep_hist:
            row = (t, body.x, body.y, body.yaw, body.v, body.delta, out.v, out.state, clear,
                   est.x - body.x, est.y - body.y)
            for key, val in zip(keys, row):
                hist[key].append(val)
        if laps is not None and done >= laps:
            outcome = 'ok'
            break
        if getattr(nav, 'phase', None) == 'FINISHED':  # épreuve en deux tours : arrêt après la ligne
            lap_times = list(nav.lap_t)
            done = float(len(lap_times))
            outcome = 'ok' if laps is None or done >= laps else 'fin'
            break
        if track.goal is not None and math.hypot(body.x - track.goal[0], body.y - track.goal[1]) < track.goal[2]:
            outcome = 'ok'  # piste ouverte : but atteint
            break
        if t + dt - t_anchor >= idle_timeout:
            outcome = 'immobile'
            break

    ms = 1000.0 * np.asarray(nav_times) if nav_times else np.zeros(1)
    hist['segments'] = track.segments
    return TwinResult(
        track=track.name,
        outcome=outcome,
        t_end=round(t + dt, 1),
        laps=round(sign * wind / (2 * math.pi), 2),
        lap_times=lap_times,
        reverses=reverses,
        contacts=contacts,
        contact_time=round(contact_time, 2),
        min_clearance=round(float(min_clear), 3),
        max_idle=round(max_idle, 1),
        final_state=state,
        stop_cause=stop_cause,
        nav_ms=(round(float(ms.mean()), 1), round(float(np.percentile(ms, 99)), 1), round(float(ms.max()), 1)),
        events=events,
        hist=hist,
    )
