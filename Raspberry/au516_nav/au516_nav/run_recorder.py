"""Nœud d'enregistrement automatique des essais de navigation autonome (lancé par navigation.launch.py).

Démarre un essai dès que la navigation est activée (/nav/enable true, ou premier /nav/state actif si
autostart) et le termine 10 s après la désactivation ou à l'arrêt du lancement. Les 20 s qui précèdent
l'activation sont incluses. Tout est écrit dans ~/au516_runs/essai_AAAAMMJJ_HHMMSS/ (voir runlog.py).

Processus séparé du navigateur : une erreur ici n'arrête jamais la voiture.
"""
import glob
import math
import os

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rclpy.time import Time
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from rcl_interfaces.msg import Log
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Float32MultiArray, String
import tf2_ros

from au516_nav.runlog import RunLogger

try:
    from rclpy.executors import ExternalShutdownException
except ImportError:  # anciennes versions
    ExternalShutdownException = KeyboardInterrupt


def _yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class RunRecorder(Node):
    def __init__(self):
        super().__init__('run_recorder')
        dp = self.declare_parameter
        out_dir = dp('out_dir', '~/au516_runs').value
        cfg = []
        try:
            from ament_index_python.packages import get_package_share_directory
            cfg = sorted(glob.glob(os.path.join(get_package_share_directory('au516_nav'), 'config', '*.yaml')))
        except Exception:
            pass
        import au516_nav
        self.rec = RunLogger(out_dir, pre_s=dp('pre_s', 20.0).value, post_s=dp('post_s', 10.0).value,
                             flush_s=dp('flush_s', 20.0).value, map_every_s=dp('map_every_s', 5.0).value,
                             config_files=cfg, code_dirs=[os.path.dirname(au516_nav.__file__)],
                             clock=self.now, log=lambda m: self.get_logger().info(m))
        self.last_state = None
        self.tf = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf, self)

        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        sub = self.create_subscription
        sub(LaserScan, '/scan', self.safe(self.scan_cb), qos_profile_sensor_data)
        sub(Odometry, '/odom', self.safe(self.odom_cb), 50)
        sub(Float32MultiArray, '/wheel_speeds', self.safe(self.wheel_cb), 50)
        sub(Twist, '/cmd_vel', self.safe(lambda m: self.rec.add('cmd', (self.now(), m.linear.x, m.angular.z))), 50)
        sub(Bool, '/nav/enable', self.safe(self.enable_cb), 10)
        sub(String, '/nav/state', self.safe(self.state_cb), 10)
        sub(String, '/nav/debug', self.safe(self.debug_cb), 50)
        sub(OccupancyGrid, '/map', self.safe(self.map_cb), map_qos)
        sub(Log, '/rosout', self.safe(self.log_cb), 200)
        sub(String, '/nav/race_plan', self.safe(self.race_plan_cb), map_qos)  # trajectoire du tour rapide
        sub(String, '/nav/race_status', self.safe(self.race_status_cb), 10)
        self.last_race = None
        self.create_timer(0.5, self.safe(self.rec.tick))
        self.get_logger().info('run_recorder prêt : essais enregistrés dans %s' % self.rec.root)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def safe(self, fn):
        """Aucune exception ne sort d'un rappel : l'enregistreur ne doit jamais tomber."""
        def wrapped(*a):
            try:
                fn(*a)
            except Exception as e:
                self.get_logger().warn('enregistreur : %s: %s' % (type(e).__name__, e), throttle_duration_sec=5.0)
        return wrapped

    # ------------------------------------------------------------------ rappels
    def scan_cb(self, m):
        t = self.now()
        self.rec.add_scan(t, m.ranges, m.angle_min, m.angle_increment)
        try:  # pour mesurer le décalage scan / odométrie et l'âge de la correction SLAM
            tmo = Time.from_msg(self.tf.lookup_transform('map', 'odom', Time()).header.stamp).nanoseconds * 1e-9
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException):
            tmo = float('nan')
        self.rec.add('scanstamp', (t, Time.from_msg(m.header.stamp).nanoseconds * 1e-9, m.scan_time, tmo))
        for frame, kind in (('map', 'slam'), ('odom', 'odompose')):
            try:
                tr = self.tf.lookup_transform(frame, 'base_link', Time())
                age = t - Time.from_msg(tr.header.stamp).nanoseconds * 1e-9
                if frame == 'map' and age > 1.0:
                    continue  # pose SLAM périmée : le navigateur passe lui aussi en odométrie
                p = tr.transform
                self.rec.add(kind, (t, p.translation.x, p.translation.y, _yaw(p.rotation)))
            except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException):
                pass

    def odom_cb(self, m):
        p = m.pose.pose
        self.rec.add('odom', (self.now(), p.position.x, p.position.y, _yaw(p.orientation),
                              m.twist.twist.linear.x, m.twist.twist.angular.z))

    def wheel_cb(self, m):
        if len(m.data) >= 2:
            self.rec.add('wheel', (self.now(), m.data[0], m.data[1]))

    def enable_cb(self, m):
        if m.data:
            self.rec.start('/nav/enable true')
            self.rec.event('activation')
        else:
            self.rec.event('desactivation')
            self.rec.request_stop('/nav/enable false')

    def state_cb(self, m):
        s = m.data
        if not self.rec.active and not s.startswith('SAFE_STOP'):
            self.rec.start('navigateur actif (%s)' % s)  # autostart : pas de /nav/enable
        if s != self.last_state:
            self.rec.event('etat', etat=s, avant=self.last_state)
            self.last_state = s

    def debug_cb(self, m):
        import json
        try:
            rec = json.loads(m.data)
        except ValueError:
            rec = {'brut': m.data}
        self.rec.add_debug(self.now(), rec)

    def race_plan_cb(self, m):
        import json
        if self.rec.active:  # events.jsonl : prévu / suivi comparables après coup (tools/analyse_run.py)
            self.rec.event('trajectoire_course', plan=json.loads(m.data))

    def race_status_cb(self, m):
        import json
        st = json.loads(m.data)
        key = (st.get('phase'), st.get('laps'), st.get('map_frozen'))
        if key != self.last_race and self.rec.active:
            self.rec.event('course', **{k: v for k, v in st.items() if k != 'target'})
            self.last_race = key

    def map_cb(self, m):
        o = m.info.origin
        self.rec.add_map(self.now(), m.data, m.info.width, m.info.height, m.info.resolution,
                         o.position.x, o.position.y, _yaw(o.orientation))

    def log_cb(self, m):
        if m.name == self.get_name() or m.level < 20:  # pas nos propres messages ni le DEBUG
            return
        self.rec.event('journal', t=m.stamp.sec + m.stamp.nanosec * 1e-9, noeud=m.name,
                       niveau={20: 'INFO', 30: 'WARN', 40: 'ERROR', 50: 'FATAL'}.get(m.level, str(m.level)),
                       msg=m.msg)


def main(args=None):
    rclpy.init(args=args)
    node = RunRecorder()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.rec.close('arrêt du lancement')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
