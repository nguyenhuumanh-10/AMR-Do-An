from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='robot_iekf',
            executable='iekf_odom',
            name='robot_iekf_odom',
            output='screen',
            parameters=[{
                'serial_rx_topic': '/robot_base/serial_rx',
                'reference_odom_topic': '/wheel/odom',
                'output_odom_topic': '/iekf/odom',
                'status_topic': '/iekf/status',
                'odom_frame': 'odom',
                'base_frame': 'base_footprint',
                'track_m': 0.250,
                'iterations': 4,
                'publish_tf': True,
            }],
        )
    ])
