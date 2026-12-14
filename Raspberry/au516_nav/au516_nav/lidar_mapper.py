"""Nœud de carte LiDAR « maison » (nav_core/lidarmap.py) : remplace slam_toolbox.

Entrées : /scan, TF odom -> base_link (pico_bridge).
Sorties : TF map -> odom (20 Hz), /map (nav_msgs/OccupancyGrid, 1 Hz si elle a changé), comme
slam_toolbox : local_navigator, run_recorder et slam_web n'ont rien à changer.

Tour 1 : carte construite au fil des scans ; au premier repassage, boucle fermée et carte figée ;
ensuite, localisation sur cette carte (aucune dérive d'un tour à l'autre). Voir nav_core/lidarmap.py.
"""

import math

import numpy as np
import rclpy
import rclpy.executors
from rclpy.node import Node
from rclpy.duration import Duration
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rclpy.time import Time
from geometry_msgs.msg import TransformStamped, Pose, PoseArray
from std_msgs.msg import Bool
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
import tf2_ros

from au516_nav.nav_core.lidarmap import LidarMapper, scan_to_base


def _yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class LidarMapperNode(Node):
    def __init__(self):
        super().__init__('lidar_mapper')
        dp = self.declare_parameter
        self.map_frame = dp('map_frame', 'map').value
        self.odom_frame = dp('odom_frame', 'odom').value
        self.base_frame = dp('base_frame', 'base_link').value
        self.laser_x = dp('laser_x', 0.22).value
        self.laser_yaw = dp('laser_yaw', math.pi).value
        self.rmax = dp('max_range', 4.0).value
        # le scan reçu est ~0,06 s plus ancien que son horodatage (mesuré sur l'essai du 2026-10-10)
        self.scan_offset = dp('scan_time_offset', 0.06).value
        self.mapper = LidarMapper(log=lambda s: self.get_logger().info(s))
        self.tf_buf = tf2_ros.Buffer(cache_time=Duration(seconds=10.0))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buf, self)
        self.tf_pub = tf2_ros.TransformBroadcaster(self)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.map_pub = self.create_publisher(OccupancyGrid, '/map', qos)
        # carte figée (fin du tour 1) et poses corrigées des keyframes : le tour rapide attend ce signal
        self.frozen_pub = self.create_publisher(Bool, '/lidar_map/frozen', qos)
        self.traj_pub = self.create_publisher(PoseArray, '/lidar_map/trajectory', qos)
        self.frozen_pub.publish(Bool(data=False))
        self.create_subscription(LaserScan, '/scan', self.scan_cb, qos_profile_sensor_data)
        self.create_timer(0.05, self.publish_tf)
        self.create_timer(1.0, self.publish_map)
        self.map_version = -1
        self.n_scans = 0
        self.mode = None
        self.get_logger().info('lidar_mapper pret (carte LiDAR maison, remplace slam_toolbox)')

    def odom_at(self, stamp):
        for t in (stamp, Time()):  # instant du scan, sinon la plus récente
            try:
                tr = self.tf_buf.lookup_transform(self.odom_frame, self.base_frame, t)
                p, q = tr.transform.translation, tr.transform.rotation
                return np.array([p.x, p.y, _yaw(q)])
            except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException):
                continue
        return None

    def scan_cb(self, m):
        try:
            stamp = Time.from_msg(m.header.stamp) - Duration(seconds=self.scan_offset)
            odom = self.odom_at(stamp)
            if odom is None:
                self.get_logger().warn('pas de TF odom -> base_link : scan ignore', throttle_duration_sec=2.0)
                return
            pts = scan_to_base(m.ranges, m.angle_min, m.angle_increment, rmax=self.rmax,
                               laser_x=self.laser_x, laser_yaw=self.laser_yaw)
            self.mapper.step(pts, odom)
            self.n_scans += 1
            if self.mapper.mode != self.mode:
                self.mode = self.mapper.mode
                self.get_logger().info('mode : %s' % ('cartographie (tour 1)' if self.mode == 'carto'
                                                      else 'localisation sur la carte figee'))
                if self.mode == 'loc':
                    self.publish_frozen()
            if self.n_scans % 100 == 0:
                T = np.array(self.mapper.timing[-100:]) * 1000
                self.get_logger().info('calcul : mediane %.1f ms, max %.0f ms (100 derniers scans)' % (
                    np.median(T), T.max()))
        except Exception as e:  # ne jamais tomber : la navigation dépend de la TF map -> odom
            self.get_logger().error('scan_cb : %s: %s' % (type(e).__name__, e), throttle_duration_sec=2.0)

    def publish_frozen(self):
        pa = PoseArray()
        pa.header.stamp = self.get_clock().now().to_msg()
        pa.header.frame_id = self.map_frame
        for k in self.mapper.kf:
            x, y, th = k['pose']
            p = Pose()
            p.position.x, p.position.y = float(x), float(y)
            p.orientation.z, p.orientation.w = math.sin(th / 2.0), math.cos(th / 2.0)
            pa.poses.append(p)
        self.traj_pub.publish(pa)  # avant le signal : le navigateur remplace sa trace dès qu'il le reçoit
        self.frozen_pub.publish(Bool(data=True))

    def publish_tf(self):
        if self.mapper.pose is None:
            return
        x, y, th = self.mapper.map_T_odom()
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id, t.child_frame_id = self.map_frame, self.odom_frame
        t.transform.translation.x, t.transform.translation.y = float(x), float(y)
        t.transform.rotation.z, t.transform.rotation.w = math.sin(th / 2.0), math.cos(th / 2.0)
        self.tf_pub.sendTransform(t)

    def publish_map(self):
        occ = self.mapper.occ
        if occ is None or self.mapper.occ_version == self.map_version:
            return
        self.map_version = self.mapper.occ_version
        g = occ.grid()
        rows, cols = np.nonzero(g >= 0)
        if rows.size == 0:
            return
        m = 20  # marge de cases inconnues autour de la zone connue
        r0, r1 = max(rows.min() - m, 0), min(rows.max() + m + 1, g.shape[0])
        c0, c1 = max(cols.min() - m, 0), min(cols.max() + m + 1, g.shape[1])
        g = g[r0:r1, c0:c1]
        msg = OccupancyGrid()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.map_frame
        msg.info.resolution = float(occ.res)
        msg.info.width, msg.info.height = int(g.shape[1]), int(g.shape[0])
        msg.info.origin.position.x = float(occ.ox + c0 * occ.res)
        msg.info.origin.position.y = float(occ.oy + r0 * occ.res)
        msg.info.origin.orientation.w = 1.0
        msg.data = g.ravel().tolist()
        self.map_pub.publish(msg)


def main():
    rclpy.init()
    node = LidarMapperNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
