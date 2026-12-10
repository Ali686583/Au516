"""Matériel : RPLIDAR C1 (/scan), TF statique base_link -> laser, pont série Pico (/odom + TF)."""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from au516_nav.calibration import load_physical, bridge_parameters, laser_arguments


# Nom USB stable du RPLIDAR C1 (le câble FTDI du Pico a un autre identifiant)
LIDAR_PORT = (
    '/dev/serial/by-id/usb-Silicon_Labs_CP2102N_USB_to_UART_Bridge_Controller_'
    'b0b32cfd4170f01181c594301045c30f-if00-port0'
)


def generate_launch_description():
    share = get_package_share_directory('au516_nav')
    physical = load_physical(share)
    lc = LaunchConfiguration
    args = [
        DeclareLaunchArgument('lidar', default_value='true'),
        DeclareLaunchArgument('lidar_port', default_value=LIDAR_PORT),
        DeclareLaunchArgument('lidar_scan_mode', default_value='DenseBoost'),
        DeclareLaunchArgument('dry_run', default_value='false'),
    ]
    lidar = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('rplidar_ros'), 'launch', 'rplidar_c1_launch.py'
            )
        ),
        launch_arguments={
            'serial_port': lc('lidar_port'),
            'serial_baudrate': '460800',
            'scan_mode': lc('lidar_scan_mode'),
            'frame_id': 'laser',
        }.items(),
        condition=IfCondition(lc('lidar')),
    )
    static_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_to_laser',
        arguments=laser_arguments(physical),
    )
    bridge = Node(
        package='au516_nav',
        executable='pico_bridge',
        name='pico_bridge',
        output='screen',
        parameters=[os.path.join(share, 'config', 'pico_bridge.yaml'), bridge_parameters(physical), {'dry_run': lc('dry_run')}],
    )
    return LaunchDescription(args + [lidar, static_tf, bridge])
