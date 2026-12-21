import os
import yaml

from ament_index_python.packages import get_package_share_directory, get_package_prefix
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition
from launch_ros.actions import Node


def generate_launch_description():

    params = os.path.join(
        get_package_share_directory('robot_nav'),
        'config',
        'nav2_params.yaml'
    )

    share = get_package_share_directory('robot_nav')
    with open(os.path.join(get_package_share_directory('robot_warehouse'),
                           'config', 'warehouse.yaml'), encoding='utf-8') as stream:
        geometry = yaml.safe_load(stream)['virtual_warehouse']
    with open(params, encoding='utf-8') as stream:
        decel = yaml.safe_load(stream)['velocity_smoother']['ros__parameters']['max_decel']
    bt_dir = os.path.join(share, 'behavior_trees')
    autostart = LaunchConfiguration('autostart')
    enable_docking = LaunchConfiguration('enable_pallet_docking')
    docking_params = os.path.join(
        get_package_share_directory('robot_pallet'),
        'config', 'nav2_pallet_docking.yaml')
    tf_remaps = [
        ('/tf', 'tf'),
        ('/tf_static', 'tf_static')
    ]

    def nav_node(package, executable, name, remap=None, extra=None):
        return Node(
            package=package,
            executable=executable,
            name=name,
            output='screen',
            parameters=[params] + (extra or []),
            remappings=tf_remaps + (remap or [])
        )

    lifecycle = [
        'controller_server',
        'smoother_server',
        'planner_server',
        'behavior_server',
        'survey_behavior_server',
        'bt_navigator',
        'waypoint_follower',
        'velocity_smoother'
    ]

    return LaunchDescription([
        DeclareLaunchArgument(
            'autostart', default_value='true'
        ),
        DeclareLaunchArgument(
            'enable_pallet_docking', default_value='true'
        ),

        nav_node(
            'nav2_controller',
            'controller_server',
            'controller_server',
            [('cmd_vel', 'cmd_vel_nav_raw')]
        ),

        nav_node(
            'nav2_smoother',
            'smoother_server',
            'smoother_server'
        ),

        nav_node(
            'nav2_planner',
            'planner_server',
            'planner_server'
        ),

        nav_node(
            'nav2_behaviors',
            'behavior_server',
            'behavior_server',
            [('cmd_vel', 'cmd_vel_nav_raw')]
        ),

        # Second Nav2 behavior server: slow Spin only for camera survey.
        # Both publish to the same Nav2 raw velocity path, but Task Manager
        # forbids overlapping actions so only one Spin server moves at a time.
        nav_node(
            'nav2_behaviors',
            'behavior_server',
            'survey_behavior_server',
            [('cmd_vel', 'cmd_vel_nav_raw')]
        ),

        nav_node(
            'nav2_bt_navigator',
            'bt_navigator',
            'bt_navigator',
            extra=[{
                'default_nav_to_pose_bt_xml': os.path.join(bt_dir, 'general_navigate_to_pose_w_replanning_and_recovery.xml'),
                'default_nav_through_poses_bt_xml': os.path.join(bt_dir, 'general_navigate_through_poses_w_replanning_and_recovery.xml'),
            }]
        ),

        nav_node(
            'nav2_waypoint_follower',
            'waypoint_follower',
            'waypoint_follower'
        ),

        nav_node(
            'nav2_velocity_smoother',
            'velocity_smoother',
            'velocity_smoother',
            [
                ('cmd_vel', 'cmd_vel_task_raw'),
                ('cmd_vel_smoothed', 'cmd_vel_nav_candidate')
            ]
        ),

        # Run the OpenNav build from this robot workspace explicitly.
        # Preserve ROS node name, params, topic remaps, and lifecycle manager.
        ExecuteProcess(
            cmd=[
                os.path.join(get_package_prefix('opennav_docking'),
                             'lib', 'opennav_docking', 'opennav_docking'),
                '--ros-args',
                '-r', '__node:=docking_server',
                '--params-file', docking_params,
                '-r', '/tf:=tf',
                '-r', '/tf_static:=tf_static',
                '-r', 'cmd_vel:=/robot_task/dock_nav2_cmd',
                '-r', 'detected_dock_pose:=/robot_task/pallet_dock_pose',
            ],
            output='screen',
            condition=IfCondition(enable_docking),
        ),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_pallet_docking',
            output='screen',
            condition=IfCondition(enable_docking),
            parameters=[{
                'use_sim_time': False,
                'autostart': autostart,
                'node_names': ['docking_server']
            }]
        ),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_navigation',
            output='screen',
            parameters=[{
                'use_sim_time': False,
                'autostart': autostart,
                'node_names': lifecycle
            }]
        ),

        Node(
            package='robot_nav',
            executable='scan_guard.py',
            name='scan_guard',
            output='screen',
            parameters=[{
                'use_sim_time': False,
                # Saved installation geometry already reviewed for this robot.
                # ScanGuard continues to STOP on stale scan/odom, invalid
                # footprint or collision. No manual param set each session.
                'motion_enabled': True,
                'geometry_verified': True,
                'footprint_length_m': float(geometry['robot_length_m']),
                'footprint_width_m': float(geometry['robot_width_m']),
                'storage_linear_decel_mps2': abs(float(decel[0])),
                'storage_angular_decel_radps2': abs(float(decel[2])),
            }]
        )
    ])
