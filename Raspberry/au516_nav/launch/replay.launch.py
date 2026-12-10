"""Rejeu isolé : aucune interface matérielle, sorties de commande remappées."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from au516_nav.calibration import load_physical, vehicle_parameters


def generate_launch_description():
    share = get_package_share_directory('au516_nav')
    return LaunchDescription([
        DeclareLaunchArgument('slam_params', default_value=os.path.join(share, 'config', 'slam_toolbox.yaml')),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'slam.launch.py')),
            launch_arguments={'use_sim_time': 'true', 'slam_params': LaunchConfiguration('slam_params')}.items()),
        Node(package='au516_nav', executable='local_navigator', name='local_navigator', output='screen',
             parameters=[os.path.join(share, 'config', 'nav.yaml'),
                         vehicle_parameters(load_physical(share)),
                         {'use_sim_time': True, 'autostart': True}],
             remappings=[('/cmd_vel', '/replay/cmd_vel')]),
    ])
