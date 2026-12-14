"""Système complet sur le robot : matériel + carte (LiDAR maison ou SLAM Toolbox) + navigation (+ RViz).

mapper:=lidarmap (défaut) : nav_core/lidarmap.py (carte du tour 1 figée puis localisation).
mapper:=slam_toolbox : l'ancien SLAM (sa carte tournait de 5 à 40°/tour sur la piste).
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('au516_nav')
    lc = LaunchConfiguration

    def use(mapper):
        return IfCondition(PythonExpression(["'", lc('slam'), "' == 'true' and '", lc('mapper'), "' == '" + mapper + "'"]))

    def inc(name, **kw):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', name)), **kw
        )

    return LaunchDescription(
        [
            DeclareLaunchArgument('slam', default_value='true'),  # false : pas de carte du tout
            DeclareLaunchArgument('mapper', default_value='lidarmap'),  # ou slam_toolbox
            DeclareLaunchArgument('navigate', default_value='true'),
            DeclareLaunchArgument(
                'autostart', default_value='false'
            ),  # sur le robot : démarrage manuel
            DeclareLaunchArgument('rviz', default_value='false'),  # RViz plutôt sur le PC
            inc('robot.launch.py'),  # port LiDAR : voir robot.launch.py (lidar_port:=...)
            inc('slam.launch.py', condition=use('slam_toolbox')),
            Node(package='au516_nav', executable='lidar_mapper', name='lidar_mapper', output='screen',
                 condition=use('lidarmap')),
            inc(
                'navigation.launch.py',
                condition=IfCondition(lc('navigate')),
                launch_arguments={'autostart': lc('autostart'), 'use_map': lc('slam')}.items(),
            ),
            Node(
                package='rviz2',
                executable='rviz2',
                arguments=['-d', os.path.join(share, 'rviz', 'au516_nav.rviz')],
                condition=IfCondition(lc('rviz')),
            ),
        ]
    )
