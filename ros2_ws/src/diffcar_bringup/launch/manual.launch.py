#!/usr/bin/env python3
"""只开图传 + 网桥，用于手动遥控调车。"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('diffcar_bringup')
    params = os.path.join(share, 'config', 'params.yaml')
    car_ip = LaunchConfiguration('car_ip')

    return LaunchDescription([
        DeclareLaunchArgument('car_ip', default_value='192.168.4.1'),
        Node(package='diffcar_bridge', executable='camera_node', name='camera_node',
             output='screen', parameters=[params, {'car_ip': car_ip}]),
        Node(package='diffcar_bridge', executable='bridge_node', name='esp32_bridge',
             output='screen', parameters=[params, {'car_ip': car_ip}]),
    ])
