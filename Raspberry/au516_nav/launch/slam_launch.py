"""Mode manuel : même pont, calibration et SLAM que le mode autonome.

Aucun navigateur lancé. Téléopération via tools/teleop_kb.py (/cmd_vel).
Les anciens serial_bridge/odometry_node et /cmd_drive restent des outils
historiques : ne pas les lancer avec cette chaîne.
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    share = get_package_share_directory('au516_nav')
    def inc(name):
        return IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(share, 'launch', name)))
    return LaunchDescription([inc('robot.launch.py'), inc('slam.launch.py')])
