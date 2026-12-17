#!/usr/bin/env python3
"""整套启动：图传 + 网桥 + 车道线 + 避障 + 限速牌 + 巡线 + 状态机。"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('diffcar_bringup')
    default_params = os.path.join(share, 'config', 'params.yaml')

    car_ip = LaunchConfiguration('car_ip')
    params_file = LaunchConfiguration('params_file')
    use_rviz = LaunchConfiguration('use_rviz')
    use_sign = LaunchConfiguration('use_sign')

    common = [params_file, {'car_ip': car_ip}]

    return LaunchDescription([
        DeclareLaunchArgument('car_ip', default_value='192.168.4.1'),
        DeclareLaunchArgument('params_file', default_value=default_params),
        DeclareLaunchArgument('use_rviz', default_value='false'),
        DeclareLaunchArgument('use_sign', default_value='true'),

        Node(package='diffcar_bridge', executable='camera_node',
             name='camera_node', output='screen', parameters=common),
        Node(package='diffcar_bridge', executable='bridge_node',
             name='esp32_bridge', output='screen', parameters=common),
        Node(package='diffcar_perception', executable='lane_node',
             name='lane_node', output='screen', parameters=common),
        Node(package='diffcar_perception', executable='obstacle_node',
             name='obstacle_node', output='screen', parameters=common),
        Node(package='diffcar_perception', executable='sign_node',
             name='sign_node', output='screen', parameters=common,
             condition=IfCondition(use_sign)),
        Node(package='diffcar_bringup', executable='line_follow_node',
             name='line_follow_node', output='screen', parameters=common),
        Node(package='diffcar_bringup', executable='mission_node',
             name='mission_node', output='screen', parameters=common),

        ExecuteProcess(cmd=['rviz2', '-d', os.path.join(share, 'config', 'car.rviz')],
                       condition=IfCondition(use_rviz), output='screen'),
    ])
