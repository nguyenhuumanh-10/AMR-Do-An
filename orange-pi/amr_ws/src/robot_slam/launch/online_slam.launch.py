import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():

    config = os.path.join(
        get_package_share_directory('robot_slam'),
        'config',
        'slam_online.yaml'
    )

    return LaunchDescription([
        DeclareLaunchArgument('respawn_slam', default_value='true'),
        Node(
            package='slam_toolbox',
            executable='async_slam_toolbox_node',
            respawn=LaunchConfiguration('respawn_slam'),
            respawn_delay=1.0,
            name='slam_toolbox',
            output='screen',
            parameters=[
                config,
                {'use_sim_time': False}
            ]
        )
    ])
