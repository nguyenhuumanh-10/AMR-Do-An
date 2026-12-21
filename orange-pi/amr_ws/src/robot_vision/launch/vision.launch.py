#!/usr/bin/env python3
import os

from launch import LaunchDescription
from launch_ros.actions import Node

from ament_index_python.packages import (
    get_package_share_directory
)


def generate_launch_description():

    package_dir = get_package_share_directory(
        'robot_vision'
    )

    config_file = os.path.join(
        package_dir,
        'config',
        'vision.yaml'
    )

    vision_node = Node(
        package='robot_vision',
        executable='vision_node',
        name='robot_vision',
        output='screen',
        parameters=[config_file]
    )

    return LaunchDescription([
        vision_node
    ])
