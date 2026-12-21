#!/usr/bin/env python3
"""AMR bringup: launch each original ROS 2 stage as soon as its process starts.

No 90s topic/TF/IMU readiness gates, no Wi-Fi dependency.
Stages are sequentially included after matching ProcessStarted events.
Starting a process does NOT guarantee that its topics, TF, or lifecycle are ready.

ros2 launch amr_bringup amr_system_ordered.launch.py
"""

from pathlib import Path
import os

from launch_ros.actions import Node

from launch import LaunchDescription
from launch.actions import (
    EmitEvent,
    ExecuteLocal,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.event_handlers import OnProcessStart, OnProcessExit, OnExecutionComplete
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource


# Stage order unchanged. Nav includes OpenNav Docking, do NOT start a second server.
# Exact match is based on process names, not on message arrival or TF stamps.
STAGES = (
    ('model', 'robot_model', 'model.launch.py', {},
     ('robot_state_publisher',)),
    ('bridge', 'robot_esp32_nav2_bridge', 'bridge.launch.py', {},
     ('bridge', 'robot_esp32_nav2_bridge')),
    ('lidar', 'robot_slam', 'ld14.launch.py', {},
     ('ldlidar', 'ld14', 'lidar')),
    ('iekf', 'robot_iekf', 'iekf_active.launch.py', {},
     ('iekf',)),
    ('slam', 'robot_slam', 'online_slam.launch.py', {'use_sim_time': 'false', 'respawn_slam': 'false'},
     ('slam_toolbox',)),
    ('nav', 'robot_nav', 'navigation.launch.py',
     {'autostart': 'true', 'enable_pallet_docking': 'true', 'use_sim_time': 'false'},
     ('controller_server', 'planner_server', 'bt_navigator',
      'lifecycle_manager_navigation', 'navigation_lifecycle_manager',
      'docking_server', 'nav2_container')),
    ('vision', 'robot_vision', 'vision.launch.py', {},
     ('vision', 'pallet_detector', 'pallet_camera')),
    ('task', 'robot_task_manager', 'task.launch.py', {},
     ('task_manager',)),
)

# Only guards against a launch that failed to create its expected node process.
# NOT a mandatory sleep: next stage starts immediately on the ProcessStarted event.
PROCESS_START_FAILURE_TIMEOUT_S = 12.0


def _find_launch(package, filename):
    """Resolve existing launch files; keep the original project packages intact."""
    from ament_index_python.packages import (
        PackageNotFoundError, get_package_share_directory,
    )

    options = [(package, filename)]
    if package == 'robot_slam' and filename == 'ld14.launch.py':
        options.append(('ldlidar_ros2', filename))

    checked = []
    for pkg, file in options:
        try:
            share = Path(get_package_share_directory(pkg))
            candidate = share / 'launch' / file
            checked.append(str(candidate))
            if candidate.is_file():
                return candidate, pkg
        except PackageNotFoundError:
            checked.append('uninstalled: ' + pkg)

        candidate = Path.home() / 'amr_ws' / 'src' / pkg / 'launch' / file
        checked.append(str(candidate))
        if candidate.is_file():
            return candidate, pkg

    raise FileNotFoundError(
        '%s/%s not found. Checked: %s' %
        (package, filename, '; '.join(checked)))


def _action_process_name(action):
    """Process name as used by launch / log lines like [bridge-3]."""
    details = getattr(action, 'process_details', None) or {}
    if details:
        name = str(details.get('name', ''))
        cmd = ' '.join(str(value) for value in (details.get('cmd') or []))
        if name or cmd:
            return (name + ' ' + cmd).lower()
    for attribute in ('name', 'node_name'):
        value = getattr(action, attribute, None)
        if isinstance(value, str) and value:
            return value.lower()
        if isinstance(value, (tuple, list)):
            # On some launch_ros versions names are text substitutions.
            pieces = [str(v) for v in value]
            if pieces:
                return ''.join(pieces).lower()
    # Last resort: executable action description, no ROS traffic required.
    try:
        return str(action.describe()).lower()
    except Exception:
        return ''


def _stage_actions(index, resolved):
    stage, package, filename, arguments, accepted_names = STAGES[index]
    path, actual_package = resolved[index]
    state = {'started': False}

    def matched(action):
        if state['started']:
            return False
        name = _action_process_name(action)
        return any(token in name for token in accepted_names)

    def process_started(event, context):
        if state['started'] or context.is_shutdown:
            return []
        state['started'] = True
        name = _action_process_name(event.action)
        lines = [LogInfo(msg='[AMR] STARTED %d/%d %s (process=%s).'
                         % (index + 1, len(STAGES), stage, name))]
        if index + 1 < len(STAGES):
            lines.extend(_stage_actions(index + 1, resolved))
        else:
            lines.append(LogInfo(msg='[AMR] ALL 8 LAUNCH STAGES STARTED.'))
            latch = os.environ.get('AMR_AUTO_START_LATCH')
            if latch and not Path(latch).exists():
                lines.append(Node(
                    package='amr_bringup', executable='amr_auto_start.py',
                    name='amr_auto_start', output='screen'))
            elif latch:
                lines.append(LogInfo(msg='[AMR] AUTO_START_ALREADY_REQUESTED: '
                    'fresh nodes only; no automatic new physical mission after reset.'))
            else:
                lines.append(LogInfo(msg='[AMR] Manual START mode.'))
        return lines

    def start_timeout(context):
        if state['started'] or context.is_shutdown:
            return []
        return [
            LogInfo(msg='[AMR ERROR] %s: no matching process started in %.0fs; '
                        'expected name containing %s; check the launch output.'
                        % (stage, PROCESS_START_FAILURE_TIMEOUT_S,
                           ', '.join(accepted_names))),
            EmitEvent(event=Shutdown(reason='AMR process not started: ' + stage)),
        ]

    return [
        LogInfo(msg='[AMR] START %d/%d %s: %s/%s'
                    % (index + 1, len(STAGES), stage, actual_package, filename)),
        RegisterEventHandler(OnProcessStart(
            target_action=matched, on_start=process_started)),
        # Starts only the stage's *existing* launch; no duplicate node creation.
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(path)),
            launch_arguments=arguments.items(),
        ),
        TimerAction(
            period=PROCESS_START_FAILURE_TIMEOUT_S,
            actions=[OpaqueFunction(function=start_timeout)],
        ),
    ]


def generate_launch_description():
    # Validate file existence before any nodes are launched.
    resolved = [_find_launch(package, filename)
                for _, package, filename, _, _ in STAGES]

    fault = {'latched': False}

    def fail_session(reason, context):
        if context.is_shutdown or fault['latched']:
            return []
        fault['latched'] = True
        return [LogInfo(msg=reason), EmitEvent(event=Shutdown(reason=reason))]

    def on_child_exit(event, context):
        # Every launched process is persistent in these eight original stages.
        # A clean but unexpected exit is a failure too. Normal Ctrl+C is not.
        name = getattr(event, 'process_name', None) or _action_process_name(event.action)
        return fail_session('AMR_SESSION_FAULT: %s exit=%s' % (name, event.returncode), context)

    def on_process_complete(event, context):
        # A spawn exception can complete the ExecuteLocal action without
        # emitting ProcessStarted or ProcessExited (Humble).
        return fail_session('AMR_SESSION_FAULT: process action completed: ' +
                            _action_process_name(event.action), context)

    return LaunchDescription([
        RegisterEventHandler(OnProcessExit(on_exit=on_child_exit)),
        RegisterEventHandler(OnExecutionComplete(
            target_action=lambda action: isinstance(action, ExecuteLocal),
            on_completion=on_process_complete)),
        SetEnvironmentVariable(name='ROS_LOCALHOST_ONLY', value='1'),
        LogInfo(msg='[AMR] ROS_LOCALHOST_ONLY=1; Wi-Fi only for SSH.'),
        LogInfo(msg='[AMR] Fast bringup: advance on ProcessStarted; '
                    'NO waiting for /imu, /scan, /tf or timestamp checks.'),
        LogInfo(msg='[AMR] use_sim_time=false must remain consistent in child launches.'),
        *_stage_actions(0, resolved),
    ])
