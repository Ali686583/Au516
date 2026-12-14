"""Rejoue un essai enregistré (record_run.py) dans un slam_toolbox isolé (ROS_DOMAIN_ID à part).
Publie /scan, TF odom->base_link (odométrie enregistrée) et base_link->laser ; relève le cap SLAM.
Usage : python3 replay_slam.py rec.npz DUREE_S [yaw_scale]"""
import sys, time, math
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster, Buffer, TransformListener

d = np.load(sys.argv[1]); dur = float(sys.argv[2]); ys = float(sys.argv[3]) if len(sys.argv) > 3 else 1.0
S, ts, odom = d['scans'], d['scan_t'], d['odom']
yo = np.unwrap(odom[:, 3])
# odométrie éventuellement recalculée avec un facteur sur la vitesse de lacet
if ys != 1.0:
    x = y = 0.0; X, Y = [0.0], [0.0]; yaw = yo[0] + (yo - yo[0]) * ys
    for k in range(1, len(odom)):
        ds = math.hypot(odom[k, 1] - odom[k - 1, 1], odom[k, 2] - odom[k - 1, 2])
        sgn = 1.0 if odom[k, 4] >= 0 else -1.0
        h = 0.5 * (yaw[k] + yaw[k - 1]); x += sgn * ds * math.cos(h); y += sgn * ds * math.sin(h); X.append(x); Y.append(y)
    ox, oy, oyaw = np.array(X), np.array(Y), yaw
else:
    ox, oy, oyaw = odom[:, 1], odom[:, 2], yo

rclpy.init(); n = rclpy.create_node('replay')
pub = n.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
tb, sb = TransformBroadcaster(n), StaticTransformBroadcaster(n)
buf = Buffer(); TransformListener(buf, n)
last_map = {}
n.create_subscription(OccupancyGrid, '/map', lambda m: last_map.__setitem__('m', m),
                      QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))


def tf(parent, child, stamp, x, y, yaw):
    t = TransformStamped(); t.header.stamp = stamp; t.header.frame_id = parent; t.child_frame_id = child
    t.transform.translation.x, t.transform.translation.y = float(x), float(y)
    t.transform.rotation.z, t.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return t


sb.sendTransform(tf('base_link', 'laser', n.get_clock().now().to_msg(), 0.22, 0.0, math.pi))
time.sleep(8.0)  # laisser slam_toolbox démarrer
t_start, w0 = ts[0], time.time()
out, last_pr = [], -1
for i in range(len(S)):
    rt = ts[i] - t_start
    if rt > dur:
        break
    while time.time() - w0 < rt:
        rclpy.spin_once(n, timeout_sec=0.005)
    stamp = n.get_clock().now().to_msg()
    t = ts[i]
    tb.sendTransform(tf('odom', 'base_link', stamp, np.interp(t, odom[:, 0], ox), np.interp(t, odom[:, 0], oy), np.interp(t, odom[:, 0], oyaw)))
    m = LaserScan(); m.header.stamp = stamp; m.header.frame_id = 'laser'
    m.angle_min, m.angle_increment = float(d['amin']), float(d['inc'])
    m.angle_max = m.angle_min + m.angle_increment * (S.shape[1] - 1)
    m.range_min, m.range_max, m.scan_time = 0.15, 12.0, 0.1
    r = S[i].copy(); r[~np.isfinite(r)] = float('inf'); m.ranges = r.tolist()
    pub.publish(m)
    rclpy.spin_once(n, timeout_sec=0.0)
    if int(rt) // 5 != last_pr:
        last_pr = int(rt) // 5
        try:
            q = buf.lookup_transform('map', 'base_link', rclpy.time.Time()).transform.rotation
            out.append((rt, math.degrees(math.atan2(2 * q.w * q.z, 1 - 2 * q.z * q.z))))
        except Exception:
            pass
t_end = time.time() + 3
while time.time() < t_end:
    rclpy.spin_once(n, timeout_sec=0.05)
q = buf.lookup_transform('map', 'base_link', rclpy.time.Time()).transform.rotation
fin = math.degrees(math.atan2(2 * q.w * q.z, 1 - 2 * q.z * q.z))
if 'm' in last_map and len(sys.argv) > 4:
    m = last_map['m']
    np.savez_compressed(sys.argv[4], grid=np.array(m.data, dtype=np.int8).reshape(m.info.height, m.info.width), res=m.info.resolution)
print('cap SLAM (deg) : ' + ' '.join('%.0fs:%.0f' % o for o in out) + ' | fin %.0f' % fin)
