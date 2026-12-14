"""Essai de navigation suivi sur le Pi : active /nav/enable, suit N s, puis remet en pause (toujours).

Mesure à chaque scan la distance entre les obstacles (dès 5 cm du lidar) et la carrosserie.
"""
import math, sys, time
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String
from geometry_msgs.msg import Twist
import tf2_ros

DUR = float(sys.argv[1]) if len(sys.argv) > 1 else 60.0
LX, RO, FO, HW = 0.22, 0.06, 0.30, 0.10
rclpy.init(); n = rclpy.create_node('diag_trial')
buf = tf2_ros.Buffer(); tf2_ros.TransformListener(buf, n)
S = {'state': '?', 'v': 0.0, 'd': 9.0, 'where': '', 'scan_t': 0.0}
MIN = [9.0, '', 0.0]; t0 = time.time()


def scan_cb(m):
    r = np.array(m.ranges); a = m.angle_min + np.arange(r.size) * m.angle_increment + math.pi
    ok = np.isfinite(r) & (r > 0.05)
    x, y = LX + r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])
    body = (x > -RO) & (x < FO) & (np.abs(y) < HW)
    x, y = x[~body], y[~body]
    ex = np.maximum(np.maximum(-RO - x, x - FO), 0); ey = np.maximum(np.abs(y) - HW, 0)
    d = np.hypot(ex, ey); k = int(d.argmin())
    where = ('avant' if x[k] > FO else 'arriere' if x[k] < -RO else '') + \
            (' gauche' if y[k] > HW else ' droite' if y[k] < -HW else '')
    S.update(d=float(d[k]), where=where.strip(), scan_t=time.time())
    if S['d'] < MIN[0]:
        MIN[:] = [S['d'], S['where'], time.time() - t0]


n.create_subscription(LaserScan, '/scan', scan_cb, qos_profile_sensor_data)
n.create_subscription(String, '/nav/state', lambda m: S.__setitem__('state', m.data), 10)
n.create_subscription(Twist, '/cmd_vel', lambda m: S.__setitem__('v', m.linear.x), 10)
en = n.create_publisher(Bool, '/nav/enable', 10)


def pose():
    try:
        t = buf.lookup_transform('map', 'base_link', Time()).transform
        return t.translation.x, t.translation.y, math.degrees(2 * math.atan2(t.rotation.z, t.rotation.w))
    except Exception:
        return float('nan'), float('nan'), float('nan')


def spin(dt):
    e = time.time() + dt
    while time.time() < e:
        rclpy.spin_once(n, timeout_sec=0.02)


spin(2.0)
print('depart : obstacle le plus proche de la carrosserie %.3f m (%s)' % (S['d'], S['where']))
try:
    S['state'] = '?'; e = time.time() + 5.0
    while S['state'] == '?' and time.time() < e:  # renvoyer jusqu'à ce que le navigateur réponde
        en.publish(Bool(data=True)); spin(0.3)
    if S['state'] == '?':
        raise SystemExit('le navigateur ne repond pas a /nav/enable')
    t0 = time.time(); MIN[:] = [9.0, '', 0.0]; last = None; nxt = 0.0
    while time.time() - t0 < DUR:
        spin(0.05)
        t = time.time() - t0
        if S['state'] != last or t >= nxt:
            x, y, c = pose()
            print('t+%4.1fs | %-26s | v=%+.2f | x=%5.2f y=%5.2f cap=%4.0f | plus proche %.3f m %s' % (
                t, S['state'][:26], S['v'], x, y, c, S['d'], S['where']))
            last = S['state']; nxt = t + 1.0
finally:
    for _ in range(3):
        en.publish(Bool(data=False)); spin(0.2)
print('PAUSE envoyee. MINIMUM de l essai : %.3f m de la carrosserie (%s) a t+%.1fs' % tuple(MIN))
n.destroy_node(); rclpy.shutdown()
