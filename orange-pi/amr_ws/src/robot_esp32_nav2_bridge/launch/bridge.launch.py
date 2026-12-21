import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('robot_esp32_nav2_bridge')
    config = os.path.join(pkg, 'config', 'bridge.yaml')

    # Keep the stable by-id device as the default. It can still be overridden:
    #   ros2 launch robot_esp32_nav2_bridge bridge.launch.py port:=/dev/ttyUSB0
    port = LaunchConfiguration('port')

    return LaunchDescription([
        DeclareLaunchArgument(
            'port',
            default_value='/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0'
        ),
        Node(
            package='robot_esp32_nav2_bridge',
            executable='bridge',
            name='robot_esp32_nav2_bridge',
            output='screen',
            parameters=[
                config,
                {'port': port},
            ],
        ),
    ])
