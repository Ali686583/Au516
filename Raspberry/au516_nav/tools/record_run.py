"""Enregistre un essai : odom, vitesses des roues, cmd_vel, scans, pose SLAM (map->base_link).
Usage : python3 record_run.py DUREE_S SORTIE.npz"""
import sys, time, math
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
from std_msgs.msg import Float32MultiArray
from tf2_ros import Buffer, TransformListener

dur, out = float(sys.argv[1]), sys.argv[2]
rclpy.init()
n = rclpy.create_node('record_run')
buf = Buffer(); TransformListener(buf, n)
now = lambda: n.get_clock().now().nanoseconds * 1e-9
yaw_q = lambda q: math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
odom, wheel, cmd, slam, scans, scan_t = [], [], [], [], [], []
amin = inc = None


def odom_cb(m):
    p = m.pose.pose
    odom.append((now(), p.position.x, p.position.y, yaw_q(p.orientation), m.twist.twist.linear.x, m.twist.twist.angular.z))


def scan_cb(m):
    global amin, inc
    amin, inc = m.angle_min, m.angle_increment
    scans.append(np.asarray(m.ranges, dtype=np.float32)); scan_t.append(now())
    try:
        t = buf.lookup_transform('map', 'base_link', rclpy.time.Time())
        tr = t.transform
        slam.append((now(), tr.translation.x, tr.translation.y, yaw_q(tr.rotation)))
    except Exception:
        pass


n.create_subscription(Odometry, '/odom', odom_cb, 50)
n.create_subscription(Float32MultiArray, '/wheel_speeds', lambda m: wheel.append((now(), m.data[0], m.data[1])), 50)
n.create_subscription(Twist, '/cmd_vel', lambda m: cmd.append((now(), m.linear.x, m.angular.z)), 50)
n.create_subscription(LaserScan, '/scan', scan_cb, qos_profile_sensor_data)
t0 = time.time()
try:
    while time.time() - t0 < dur:
        rclpy.spin_once(n, timeout_sec=0.02)
finally:
    L = max((len(s) for s in scans), default=0)
    S = np.full((len(scans), L), np.inf, dtype=np.float32)
    for i, s in enumerate(scans):
        S[i, :len(s)] = s
    np.savez_compressed(out, odom=np.array(odom), wheel=np.array(wheel), cmd=np.array(cmd), slam=np.array(slam),
                        scans=S, scan_t=np.array(scan_t), amin=amin or 0.0, inc=inc or 0.0)
    print('enregistre: odom %d, roues %d, cmd %d, scans %d, poses SLAM %d -> %s'
          % (len(odom), len(wheel), len(cmd), len(scans), len(slam), out))
