#!/usr/bin/env python3

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    # LD14: chi publish du lieu quet
    # TF laser_frame do robot_state_publisher quan ly

    ldlidar_node = Node(
        package='ldlidar_ros2',
        executable='ldlidar_ros2_node',
        name='ldlidar_publisher_ld14',
        output='screen',

        parameters=[
            {'product_name': 'LDLiDAR_LD14'},

            {'laser_scan_topic_name': 'scan'},
            {'point_cloud_2d_topic_name': 'pointcloud2d'},

            # Dong bo voi URDF
            {'frame_id': 'laser_frame'},

            # Cong ket noi thuc te
            {'port_name': '/dev/serial/by-id/usb-Prolific_Technology_Inc._USB-Serial_Controller-if00-port0'},
            {'serial_baudrate': 115200},

            # Huong du lieu quet
            {'laser_scan_dir': True},

            # Khong cat goc quet
            {'enable_angle_crop_func': False},
            {'angle_crop_min': 135.0},
            {'angle_crop_max': 225.0},

            {'range_min': 0.02},
            {'range_max': 8.0}
        ]
    )

    return LaunchDescription([
        ldlidar_node
    ])
