#!/usr/bin/env python3
"""One START per bringup invocation, without waiting on START-dependent TF.

Persistent node: do not exit after success, because the ordered launch treats
unexpected process exit as a full-session fault.
"""
from contextlib import contextmanager
import os
from pathlib import Path
import time

# Names taken from the eight installed project launch descriptions, including
# the persistent Nav2, OpenNav and velocity mux processes.
EXPECTED_NODES = frozenset({
    'robot_state_publisher', 'robot_esp32_nav2_bridge',
    'ldlidar_publisher_ld14', 'robot_iekf_odom', 'slam_toolbox',
    'controller_server', 'smoother_server', 'planner_server',
    'behavior_server', 'survey_behavior_server', 'bt_navigator',
    'waypoint_follower', 'velocity_smoother', 'docking_server',
    'lifecycle_manager_navigation', 'lifecycle_manager_pallet_docking',
    'scan_guard', 'robot_vision', 'robot_task_velocity_mux',
    'robot_task_manager',
})
GRAPH_TIMEOUT_S = 60.0
REPLY_TIMEOUT_S = 10.0


def missing_nodes(graph):
    return EXPECTED_NODES - {name for name, namespace in graph if namespace == '/'}


def claim_start(path):
    """Atomic one-shot claim, retained even if the service response is lost."""
    try:
        with Path(path).open('x', encoding='utf-8') as marker:
            marker.write('START_REQUESTED\n')
            marker.flush()
            os.fsync(marker.fileno())
        return True
    except FileExistsError:
        return False


@contextmanager
def start_gate(stop_latch):
    """Serialize checking the STOP latch and sending automatic START."""
    if stop_latch:
        import fcntl

        gate = Path(stop_latch).with_suffix('.lock')
        with gate.open('a') as lock:
            fcntl.flock(lock.fileno(), fcntl.LOCK_EX)
            yield
    else:
        yield


def main():
    import rclpy
    from rclpy.node import Node
    from std_srvs.srv import Trigger

    rclpy.init()
    node = Node('amr_auto_start')
    log = node.get_logger()
    try:
        latch = os.environ.get('AMR_AUTO_START_LATCH')
        stop_latch = os.environ.get('AMR_CONTROL_STOP_LATCH')
        fault_marker = os.environ.get('AMR_APP_FAULT_MARKER')
        if not latch:
            raise RuntimeError('AUTO_START_LATCH missing; use amr_system_auto.launch.py')
        client = node.create_client(Trigger, '/robot_task/start')
        began = time.monotonic()
        last_log = -float('inf')
        # Check discovery, not lifecycle ACTIVE, map, odom or IMU DATA.
        # The original mission START initiates the ESP32 session and homing;
        # the task manager owns subsequent readiness decisions.
        while rclpy.ok():
            if fault_marker and Path(fault_marker).exists():
                log.info('AUTO_START_HELD: active ROS process fault')
                break
            if stop_latch and Path(stop_latch).exists():
                log.info('AUTO_START_HELD: operator STOP remains active')
                break
            if Path(latch).exists():
                log.info('AUTO_START_SKIPPED: already requested in this supervisor invocation')
                break
            missing = missing_nodes(node.get_node_names_and_namespaces())
            service_ready = client.service_is_ready()
            if not missing and service_ready:
                with start_gate(stop_latch):
                    if fault_marker and Path(fault_marker).exists():
                        break
                    if stop_latch and Path(stop_latch).exists():
                        log.info('AUTO_START_HELD: operator STOP remains active')
                        break
                    if not claim_start(latch):
                        break
                    log.info('AUTO_START_SEND: all expected nodes discovered; /robot_task/start')
                    future = client.call_async(Trigger.Request())
                deadline = time.monotonic() + REPLY_TIMEOUT_S
                while rclpy.ok() and not future.done() and time.monotonic() < deadline:
                    rclpy.spin_once(node, timeout_sec=0.2)
                if future.done():
                    try:
                        reply = future.result()
                        if reply.success:
                            log.info('AUTO_START_ACCEPTED: ' + reply.message)
                        else:
                            log.error('AUTO_START_REJECTED: ' + reply.message + '; no duplicate START')
                    except Exception as exc:
                        log.error('AUTO_START_REPLY_ERROR: ' + str(exc) + '; no duplicate START')
                elif rclpy.ok():
                    log.error('AUTO_START_REPLY_UNKNOWN: no duplicate START')
                break
            now = time.monotonic()
            if now - began >= GRAPH_TIMEOUT_S:
                log.error('AUTO_START_DISCOVERY_TIMEOUT: missing=' + ','.join(sorted(missing)) +
                          ' service_ready=' + str(service_ready))
                return 2  # existing ordered launch shuts down and supervisor retries
            if now - last_log >= 5.0:
                log.info('AUTO_START_WAIT: missing=' + ','.join(sorted(missing)) +
                         ' service_ready=' + str(service_ready))
                last_log = now
            rclpy.spin_once(node, timeout_sec=0.2)
        # Stay alive but never send another request. Completion/FAULT of the
        # mission does not imply physical warehouse has been reset.
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=1.0)
        return 0
    except KeyboardInterrupt:
        return 0
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
