"""Start and supervise the complete AMR session. Automatically start one mission after bringup."""
from pathlib import Path
import sys

from ament_index_python.packages import get_package_prefix
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    supervisor = Path(get_package_prefix('amr_bringup')) / 'lib' / 'amr_bringup' / 'amr_session_supervisor.py'
    return LaunchDescription([
        DeclareLaunchArgument('restart_delay_s', default_value='3.0'),
        DeclareLaunchArgument('auto_start', default_value='true',
                              description='Start one mission automatically per supervisor invocation'),
        SetEnvironmentVariable(name='ROS_LOCALHOST_ONLY', value='1'),
        ExecuteProcess(
            cmd=[sys.executable, str(supervisor), '--restart-delay',
                 LaunchConfiguration('restart_delay_s'), '--auto-start',
                 LaunchConfiguration('auto_start')],
            name='amr_session_supervisor',
            output='screen',
            sigterm_timeout='25',
            sigkill_timeout='5',
        ),
    ])
