
import os

from ament_index_python.packages import (
    get_package_share_directory
)

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    share = get_package_share_directory(
        'robot_task_manager'
    )

    params = os.path.join(
        share, 'config', 'task_params.yaml'
    )

    warehouse = os.path.join(
        get_package_share_directory('robot_warehouse'), 'config', 'warehouse.yaml'
    )

    return LaunchDescription([

        Node(
            package='robot_velocity_mux',
            executable='velocity_mux',
            name='robot_task_velocity_mux',
            output='screen',
            parameters=[params],
        ),

        Node(
            package='robot_task_manager',
            executable='task_manager',
            name='robot_task_manager',
            output='screen',
            parameters=[
                params,
                {'warehouse_config_file': warehouse}
            ],
        ),
    ])
