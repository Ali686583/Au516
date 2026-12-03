"""
Test de l'orientation (yaw) du LiDAR.

Affiche en boucle l'angle de l'objet le plus proche entre 15 et 40 cm.
Mettre la main (a la hauteur du LiDAR) devant, puis a gauche de la voiture :
    devant -> environ 0 deg
    gauche -> environ +90 deg
    droite -> environ -90 deg

Lancement sur le Pi (avec le LiDAR lance dans un autre terminal) :
    python3 ~/test_yaw_lidar.py
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

DIST_MIN = 0.15  # ignore la voiture elle-meme
DIST_MAX = 0.40  # ignore les PC, tables, personnes plus loin


def cb(msg):
    points = [
        (r, i) for i, r in enumerate(msg.ranges)
        if math.isfinite(r) and DIST_MIN < r < DIST_MAX
    ]
    if not points:
        print(f"rien entre {DIST_MIN * 100:.0f} et {DIST_MAX * 100:.0f} cm")
        return
    r, i = min(points)
    angle = math.degrees(msg.angle_min + i * msg.angle_increment)
    print(f"objet : {r:.2f} m a {angle:+.0f} deg")


def main():
    rclpy.init()
    node = Node("test_yaw_lidar")
    node.create_subscription(LaserScan, "/scan", cb, qos_profile_sensor_data)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
