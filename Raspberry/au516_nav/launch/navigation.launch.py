"""Navigation autonome : local_navigator (seul éditeur de /cmd_vel) + enregistrement automatique des essais.

record:=false pour ne pas enregistrer ; les essais vont dans ~/au516_runs (record_dir:=...)."""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('au516_nav')
    return LaunchDescription(
        [
            DeclareLaunchArgument('autostart', default_value='true'),
            DeclareLaunchArgument('use_map', default_value='true'),
            DeclareLaunchArgument('record', default_value='true'),
            DeclareLaunchArgument('record_dir', default_value='~/au516_runs'),
            Node(
                package='au516_nav',
                executable='local_navigator',
                name='local_navigator',
                output='screen',
                parameters=[
                    os.path.join(share, 'config', 'nav.yaml'),
                    {
                        'autostart': LaunchConfiguration('autostart'),
                        'use_map': LaunchConfiguration('use_map'),
                    },
                ],
            ),
            Node(  # processus séparé : ne peut pas bloquer le navigateur
                package='au516_nav',
                executable='run_recorder',
                name='run_recorder',
                output='screen',
                parameters=[{'out_dir': LaunchConfiguration('record_dir')}],
                condition=IfCondition(LaunchConfiguration('record')),
            ),
        ]
    )
