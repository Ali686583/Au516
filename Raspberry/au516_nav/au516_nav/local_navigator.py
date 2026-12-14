"""Nœud de navigation autonome : /scan (+ /map et pose SLAM) -> θ_cible -> /cmd_vel.

Rôles (cf. README_NAVIGATION.md) :
  * SLAM Toolbox : pose (TF map -> odom) et carte /map. Ce nœud ne fait PAS de SLAM.
  * Navigation locale (ici) : passages traversables, θ_cible, évitement, commande v/ω.
  * Navigation globale (ici, couche légère) : la carte pénalise les zones inconnues et les
    obstacles connus, et la mémoire d'impasses évite de retourner dans un cul-de-sac.

Ce nœud est le SEUL éditeur de /cmd_vel (pas de conflit entre contrôleurs).
"""

import json
import math
import time
from dataclasses import fields

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rclpy.time import Time
from geometry_msgs.msg import Twist, Point, PoseStamped, PoseArray
from nav_msgs.msg import OccupancyGrid, Path
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32, String, Bool, Float32MultiArray, ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray
import tf2_ros

from au516_nav.nav_core import (
    VehicleParams,
    NavParams,
    make_navigator,
    GridMap,
    DeadEndMemory,
    scan_to_points,
    differential_wheel_speeds,
    update_dataclass,
)


def quat_to_yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _declare_dataclass(node, prefix, obj):
    values = {}
    for f in fields(obj):
        default = getattr(obj, f.name)
        if isinstance(default, tuple):
            default = [float(x) for x in default]
        values[f.name] = node.declare_parameter(f'{prefix}.{f.name}', default).value
    return update_dataclass(obj, values)


class LocalNavigatorNode(Node):
    def __init__(self):
        super().__init__('local_navigator')
        self.veh = _declare_dataclass(self, 'vehicle', VehicleParams())
        self.p = _declare_dataclass(self, 'nav', NavParams())
        dp = self.declare_parameter
        self.map_frame = dp('map_frame', 'map').value
        self.odom_frame = dp('odom_frame', 'odom').value
        self.base_frame = dp('base_frame', 'base_link').value
        self.use_map = dp('use_map', True).value
        self.enabled = dp('autostart', True).value
        self.beam_stride = int(dp('beam_stride', 1).value)  # sous-échantillonnage si CPU limité

        self.memory = DeadEndMemory(self.p.deadend_memory_radius)
        self.nav = make_navigator(self.veh, self.p, self.memory, async_plan=True)  # nav.use_planner choisit lequel
        self.get_logger().info('navigateur : %s' % type(self.nav).__name__)
        self.gridmap = None
        self.last_scan_t = None
        self.last_pose_frame = None
        self.path = Path()

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        map_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.create_subscription(LaserScan, '/scan', self.scan_cb, qos_profile_sensor_data)
        self.create_subscription(OccupancyGrid, '/map', self.map_cb, map_qos)
        self.create_subscription(Bool, '/nav/enable', self.enable_cb, 10)
        # lidar_mapper : carte figée (fin du tour 1) et poses corrigées du tour 1 (tour rapide)
        self.map_frozen, self.frozen_trail, self.map_state_sent = None, None, None
        self.create_subscription(Bool, '/lidar_map/frozen', self.frozen_cb, map_qos)
        self.create_subscription(PoseArray, '/lidar_map/trajectory', self.trajectory_cb, map_qos)
        self.plan_version = 0
        self.n_race_events = 0
        self.map_hold = 5.0  # s : map -> odom en retard encore utilisé (composé avec l'odométrie)
        self.race_plan_pub = self.create_publisher(String, '/nav/race_plan', map_qos)  # trajectoire du tour rapide (JSON)
        self.race_path_pub = self.create_publisher(Path, '/nav/race_path', map_qos)  # la même, pour RViz
        self.race_status_pub = self.create_publisher(String, '/nav/race_status', 10)  # phase, tours, point visé (JSON)

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.theta_pub = self.create_publisher(Float32, '/nav/theta_target', 10)
        self.state_pub = self.create_publisher(String, '/nav/state', 10)
        self.wheel_pub = self.create_publisher(Float32MultiArray, '/nav/wheel_speeds_ideal', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/nav/markers', 10)
        self.path_pub = self.create_publisher(Path, '/nav/path', 10)
        self.debug_pub = self.create_publisher(String, '/nav/debug', 10)  # décision par scan (run_recorder)
        self.create_timer(0.05, self.watchdog)
        self.get_logger().info('local_navigator prêt (autostart=%s)' % self.enabled)

    # ------------------------------------------------------------------ entrées
    def frozen_cb(self, msg):
        self.map_frozen = bool(msg.data)

    def trajectory_cb(self, msg):
        self.frozen_trail = [(p.position.x, p.position.y, quat_to_yaw(p.orientation)) for p in msg.poses]

    def sync_race(self):
        """Carte figée -> navigateur ; trajectoire et état de l'épreuve -> topics (affichage)."""
        if not hasattr(self.nav, 'set_map_state'):
            return
        state = (self.map_frozen, None if self.frozen_trail is None else len(self.frozen_trail))
        if state != self.map_state_sent and self.map_frozen is not None:
            self.nav.set_map_state(self.map_frozen, self.frozen_trail)
            self.map_state_sent = state
        if self.nav.plan_version != self.plan_version:
            self.plan_version = self.nav.plan_version
            plan = self.nav.plan_msg()
            if plan is not None:
                self.race_plan_pub.publish(String(data=json.dumps(plan)))
                path = Path()
                path.header.frame_id, path.header.stamp = self.map_frame, self.get_clock().now().to_msg()
                for sg in plan['segments']:
                    for x, y in zip(sg['x'], sg['y']):
                        ps = PoseStamped()
                        ps.header = path.header
                        ps.pose.position.x, ps.pose.position.y = x, y
                        ps.pose.orientation.w = 1.0
                        path.poses.append(ps)
                self.race_path_pub.publish(path)
                self.get_logger().info('trajectoire du tour rapide publiée : %s' % plan['stats'])
        self.race_status_pub.publish(String(data=json.dumps(self.nav.status_msg())))

    def enable_cb(self, msg):
        if msg.data and not self.enabled:  # réactivation : navigateur remis à neuf (manœuvre, compteurs)
            self.nav = make_navigator(self.veh, self.p, self.memory, async_plan=True)
            self.map_state_sent, self.plan_version, self.n_race_events = None, 0, 0
            self.get_logger().info('navigation réactivée : navigateur réinitialisé')
        self.enabled = msg.data
        if not msg.data:
            self.stop('désactivé')

    def map_cb(self, msg):
        if not self.use_map:
            return
        o = msg.info.origin
        self.gridmap = GridMap(
            msg.data,
            msg.info.width,
            msg.info.height,
            msg.info.resolution,
            o.position.x,
            o.position.y,
            quat_to_yaw(o.orientation),
        )

    def lookup_pose(self, stamp):
        """Pose dans map (SLAM) si disponible, sinon dans odom (mode dégradé)."""
        for frame in (self.map_frame, self.odom_frame):
            try:
                tf = self.tf_buffer.lookup_transform(frame, self.base_frame, Time())
                age = (stamp - Time.from_msg(tf.header.stamp)).nanoseconds * 1e-9
                if frame == self.map_frame:
                    # map -> odom (lent, ~10 Hz, parfois en retard au gel de la carte) composé avec la
                    # dernière odométrie (50 Hz) : pose à jour même si le recalage a du retard ;
                    # map -> odom gardé jusqu'à map_hold s.
                    mo = self.tf_buffer.lookup_transform(self.map_frame, self.odom_frame, Time())
                    ob = self.tf_buffer.lookup_transform(self.odom_frame, self.base_frame, Time())
                    if (stamp - Time.from_msg(mo.header.stamp)).nanoseconds * 1e-9 > self.map_hold:
                        continue
                    a, b = mo.transform, ob.transform
                    ya, yb = quat_to_yaw(a.rotation), quat_to_yaw(b.rotation)
                    ca, sa = math.cos(ya), math.sin(ya)
                    return frame, (a.translation.x + ca * b.translation.x - sa * b.translation.y,
                                   a.translation.y + sa * b.translation.x + ca * b.translation.y, ya + yb)
                t, q = tf.transform.translation, tf.transform.rotation
                return frame, (t.x, t.y, quat_to_yaw(q))
            except (
                tf2_ros.LookupException,
                tf2_ros.ConnectivityException,
                tf2_ros.ExtrapolationException,
            ):
                continue
        return None, None

    def scan_cb(self, msg):
        now = self.get_clock().now()
        dt = (
            0.1
            if self.last_scan_t is None
            else max(1e-3, (now - self.last_scan_t).nanoseconds * 1e-9)
        )
        self.last_scan_t = now
        if not self.enabled:
            return
        s = self.beam_stride
        pts = scan_to_points(
            msg.ranges[::s],
            msg.angle_min,
            msg.angle_increment * s,
            self.p.lidar_min_range,  # msg.range_min (0,15) cachait les obstacles proches
            msg.range_max,
            self.veh,
        )

        frame, pose = self.lookup_pose(now)
        if frame != self.last_pose_frame and self.last_pose_frame is not None:
            self.get_logger().warn(f'Repère de pose : {self.last_pose_frame} -> {frame}')
            self.memory.points.clear()  # mémoire d'impasses liée au repère courant
            if hasattr(self.nav, 'frame_changed'):
                self.nav.frame_changed()  # cases parcourues, trace : liées au repère courant
        self.last_pose_frame = frame
        gm = self.gridmap if frame == self.map_frame else None
        factor = (
            1.0 if frame == self.map_frame or not self.use_map else self.p.degraded_speed_factor
        )
        if pose is None:
            factor = self.p.degraded_speed_factor

        if frame == self.map_frame:
            self.sync_race()  # avant le pas : la carte figée doit être connue du navigateur
        t0 = time.perf_counter()
        out = self.nav.step(pts, dt, pose=pose, gridmap=gm, speed_factor=factor)
        calc = time.perf_counter() - t0
        if frame == self.map_frame:
            self.sync_race()
        ev = getattr(self.nav, 'events', None)  # journal de l'épreuve (ligne, trajectoire, échecs) -> ROS
        if ev is not None:
            for t, m in ev[self.n_race_events:]:
                self.get_logger().info('course : %s' % m)
            self.n_race_events = len(ev)
        self.publish(out, frame, pose, msg.header.stamp)
        self.publish_debug(out, frame, pose, dt, calc, factor)

    def publish_debug(self, out, frame, pose, dt, calc, factor):
        """Décision du scan pour l'analyse après essai ; ne doit jamais gêner la conduite."""
        try:
            rec = {'etat': out.state, 'v': round(float(out.v), 4), 'w': round(float(out.omega), 4),
                   'cap_cible': round(math.degrees(out.theta), 1), 'calc_ms': round(calc * 1e3, 1),
                   'dt': round(dt, 3), 'repere': frame, 'vitesse_fact': factor,
                   'pose': None if pose is None else [round(v, 4) for v in pose]}
            delta = getattr(out, 'delta', None)
            if isinstance(delta, (int, float)):
                rec['braquage'] = round(float(delta), 4)
            for k, v in (out.info or {}).items():
                if isinstance(v, bool) or v is None or (isinstance(v, str) and len(v) < 80):
                    rec[k] = v
                elif isinstance(v, (int, float)) and math.isfinite(v):
                    rec[k] = round(float(v), 4)
            self.debug_pub.publish(String(data=json.dumps(rec, ensure_ascii=False)))
        except Exception as e:
            self.get_logger().warn('debug : %s' % e, throttle_duration_sec=10.0)

    def watchdog(self):
        """Perte du LiDAR : arrêt immédiat (le Pico s'arrête aussi s'il ne reçoit plus rien)."""
        if self.last_scan_t is None:
            return
        age = (self.get_clock().now() - self.last_scan_t).nanoseconds * 1e-9
        if age > self.p.scan_timeout and self.enabled:
            self.stop(f'pas de /scan depuis {age:.1f} s')

    def stop(self, reason):
        self.cmd_pub.publish(Twist())
        self.nav.ctrl.reset()
        self.state_pub.publish(String(data=f'SAFE_STOP: {reason}'))
        self.get_logger().warn(f'Arrêt de sécurité : {reason}', throttle_duration_sec=2.0)

    # ------------------------------------------------------------------ sorties
    def publish(self, out, frame, pose, stamp):
        cmd = Twist()
        cmd.linear.x, cmd.angular.z = float(out.v), float(out.omega)
        self.cmd_pub.publish(cmd)
        self.theta_pub.publish(Float32(data=float(math.degrees(out.theta))))
        self.state_pub.publish(String(data=out.state))
        if out.state != getattr(self, '_last_state', None):  # trace de chaque changement d'état
            inf = out.info or {}
            keys = ('front_clear', 'rear_clear', 'reverse_map_room', 'left_space', 'right_space', 'turn_dir',
                    'plan_run', 'plan_clear', 'plan_cost', 'kturn_side')
            self.get_logger().info(
                'etat %s -> %s | %s | tours=%d cote=%+.0f' % (
                    getattr(self, '_last_state', None), out.state,
                    ' '.join('%s=%.2f' % (k, inf[k]) for k in keys if isinstance(inf.get(k), float)),
                    self.nav.cycles, self.nav.turn_side))
            self._last_state = out.state
        vl, vr = differential_wheel_speeds(out.v, out.omega, self.veh.track)
        self.wheel_pub.publish(Float32MultiArray(data=[float(vl), float(vr)]))

        if pose is not None:
            ps = PoseStamped()
            ps.header.frame_id, ps.header.stamp = frame, stamp
            ps.pose.position.x, ps.pose.position.y = pose[0], pose[1]
            ps.pose.orientation.z, ps.pose.orientation.w = math.sin(pose[2] / 2), math.cos(
                pose[2] / 2
            )
            if self.path.header.frame_id != frame:
                self.path = Path()
            self.path.header.frame_id, self.path.header.stamp = frame, stamp
            self.path.poses.append(ps)
            self.path.poses = self.path.poses[-3000:]
            self.path_pub.publish(self.path)
        self.publish_markers(out, frame, stamp)

    def publish_markers(self, out, frame, stamp):
        ma = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        ma.markers.append(clear)
        origin = Point(x=self.veh.wheelbase * 0.5)

        def mk(mid, mtype, ns, color, scale=0.02):
            m = Marker()
            m.header.frame_id, m.header.stamp = self.base_frame, stamp
            m.ns, m.id, m.type, m.action = ns, mid, mtype, Marker.ADD
            m.scale.x = m.scale.y = m.scale.z = scale
            # float() obligatoire : le vrai rclpy refuse les entiers (plantage C, pas d'exception)
            m.color = ColorRGBA(
                r=float(color[0]), g=float(color[1]), b=float(color[2]), a=float(color[3])
            )
            m.pose.orientation.w = 1.0
            return m

        for i, q in enumerate(out.passages):  # passages candidats (orange) et choisi (vert)
            chosen = out.selected is not None and q.direction == out.selected.direction
            m = mk(
                10 + i,
                Marker.LINE_STRIP,
                'passages',
                (0.1, 0.9, 0.2, 0.9) if chosen else (1.0, 0.6, 0.1, 0.6),
                0.03 if chosen else 0.015,
            )
            r = min(q.depth, self.p.lookahead_cap)
            m.points.append(origin)
            n = max(2, int(abs(q.hi - q.lo) / 0.05))
            for k in range(n + 1):
                a = q.lo + (q.hi - q.lo) * k / n
                m.points.append(Point(x=origin.x + r * math.cos(a), y=r * math.sin(a)))
            m.points.append(origin)
            ma.markers.append(m)
            t = mk(100 + i, Marker.TEXT_VIEW_FACING, 'passage_info', (1, 1, 1, 0.9), 0.08)
            t.pose.position.x = origin.x + 0.6 * math.cos(q.direction)
            t.pose.position.y = 0.6 * math.sin(q.direction)
            t.text = f'{math.degrees(q.direction):.0f}° l={q.width:.2f} d={q.depth:.1f}'
            ma.markers.append(t)

        arrow = mk(1, Marker.ARROW, 'theta_cible', (0.2, 0.4, 1.0, 1.0), 0.04)
        arrow.points = [
            origin,
            Point(x=origin.x + 0.8 * math.cos(out.theta), y=0.8 * math.sin(out.theta)),
        ]
        arrow.scale.y, arrow.scale.z = 0.08, 0.1
        ma.markers.append(arrow)

        fp = mk(2, Marker.LINE_STRIP, 'footprint', (0.9, 0.9, 0.9, 1.0), 0.015)
        v = self.veh
        for x, y in (
            (v.front_overhang, v.width / 2),
            (-v.rear_overhang, v.width / 2),
            (-v.rear_overhang, -v.width / 2),
            (v.front_overhang, -v.width / 2),
            (v.front_overhang, v.width / 2),
        ):
            fp.points.append(Point(x=x, y=y))
        ma.markers.append(fp)

        st = mk(3, Marker.TEXT_VIEW_FACING, 'state', (1, 1, 0.2, 1), 0.12)
        st.pose.position.z = 0.4
        st.text = f'{out.state}  θ={math.degrees(out.theta):.0f}°  v={out.v:.2f}' + (
            '  ÉTROIT' if out.narrow else ''
        )
        ma.markers.append(st)

        for i, (x, y) in enumerate(self.memory.points):  # impasses connues (repère global)
            d = mk(
                200 + i,
                Marker.CYLINDER,
                'impasses',
                (1.0, 0.1, 0.1, 0.5),
                self.p.deadend_memory_radius,
            )
            d.header.frame_id = frame or self.odom_frame
            d.scale.z = 0.05
            d.pose.position.x, d.pose.position.y = x, y
            ma.markers.append(d)
        self.marker_pub.publish(ma)


def main():
    rclpy.init()
    node = LocalNavigatorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cmd_pub.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
