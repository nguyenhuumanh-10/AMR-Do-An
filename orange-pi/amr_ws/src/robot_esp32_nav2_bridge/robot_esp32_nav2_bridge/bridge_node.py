#!/usr/bin/env python3
import math
import time
import threading
from typing import Optional

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import String
from std_srvs.srv import Trigger, SetBool
from tf2_ros import TransformBroadcaster

try:
    import serial
except ImportError as exc:
    raise RuntimeError(
        "pyserial is required: sudo apt install python3-serial"
    ) from exc


def _quat_from_yaw(yaw: float):
    return 0.0, 0.0, math.sin(yaw * 0.5), math.cos(yaw * 0.5)


def _kv_tokens(line: str):
    out = {}
    for token in line.strip().split():
        if '=' not in token:
            continue
        k, v = token.split('=', 1)
        out[k.strip()] = v.strip()
    return out


class Esp32Nav2Bridge(Node):
    def __init__(self):
        super().__init__(
            'robot_esp32_nav2_bridge',
            automatically_declare_parameters_from_overrides=True,
        )

        self.port = str(self._param_any(
            ('port', 'serial_port', 'device'), '/dev/ttyUSB0'))
        self.baud = int(self._param_any(
            ('baud', 'baudrate'), 115200))
        self.cmd_vel_topic = str(self._param_any(
            ('cmd_vel_topic',), '/cmd_vel'))
        self.odom_topic = str(self._param_any(
            ('odom_topic',), '/wheel/odom'))
        self.imu_topic = str(self._param_any(
            ('imu_topic',), '/imu/data_raw'))
        self.imu_frame = str(self._param_any(
            ('imu_frame',), 'imu_link'))
        self.odom_frame = str(self._param_any(
            ('odom_frame', 'odom_frame_id'), 'odom'))
        self.base_frame = str(self._param_any(
            ('base_frame', 'base_frame_id'), 'base_link'))
        # ACTIVE_IEKF_TF_OWNER_V1: bridge keeps diagnostic /wheel/odom,
        # IEKF owns the operational odom->base_link transform.
        self.publish_odom_tf = bool(self._param_any(('publish_odom_tf',), False))

        self.nav_send_hz = float(self._param_any(
            ('nav_send_hz',), 20.0))
        self.task_spin_max_w = float(self._param_any(
            ('task_spin_max_w',), 0.07))
        self.task_spin_alpha = float(self._param_any(
            ('task_spin_alpha',), 0.08))
        self.max_v = float(self._param_any(('max_v',), 0.16))
        self.max_w = float(self._param_any(('max_w',), 1.20))
        self.nav_retry_s = float(self._param_any(('nav_retry_s',), 0.40))
        self.sync_query_s = float(self._param_any(('sync_query_s',), 0.80))
        self.task_ack_retry_s = float(self._param_any(
            ('task_ack_retry_s',), 0.25))
        self.task_ack_timeout_s = float(self._param_any(
            ('task_ack_timeout_s',), 2.0))

        self.ser = None
        self.serial_lock = threading.Lock()
        # Serialize NAV transmissions with NAV ON/OFF/STOP requests.
        # The dedicated sender is independent from the ROS serial/odom callbacks.
        self.nav_tx_lock = threading.RLock()
        self.nav_tx_stop = threading.Event()
        self.nav_tx_thread = None
        self.nav_tx_last_ok = 0.0
        self.nav_tx_max_gap_ms = 0
        self.nav_tx_count = 0
        self.nav_tx_fail_count = 0
        self.nav_tx_gap_over_deadman = 0
        self.first_motion_fault = 'NONE'
        self.esp32_motion_last_fault = 'UNKNOWN'
        self.rx_buffer = bytearray()
        self.last_connect_try = 0.0

        self.connected = False
        self.last_base_rx = 0.0
        self.last_rx = 0.0
        # True only after a valid BASE packet with fused=1 has been accepted.
        # /wheel/odom and odom->base TF must never be sourced from encoder-only pose.
        self.base_fused = False
        # RAM-only process session identifier. It changes on every bridge restart
        # and is never written to disk.
        self.session_id = int(time.monotonic_ns() & 0x7fffffff)
        # SAFE_XY_ONLY_ORIGIN_V3
        # XY_ONLY_SESSION_ORIGIN_V1

        # SESSION_ODOM_REBASE_V1
        # First valid fused pose of THIS bridge process becomes odom (0,0,0).
        # Never persisted; serial reconnect inside the same process does not
        # move the origin and therefore cannot jump odometry mid-mission.
        self.session_origin_ready = False
        self.session_origin_x = 0.0
        self.session_origin_y = 0.0
        self.session_origin_yaw = 0.0

        self.nav_requested = False
        self.nav_enabled = False
        self.nav_pending = False
        self.nav_off_ack = False
        self.nav_last_send = 0.0
        self.nav_request_started = 0.0

        self.esp_startup = 'UNKNOWN'
        self.esp_imu_ready = False
        self.esp_lift_verified = False
        self.last_sync_query = 0.0

        self.last_cmd_v = 0.0
        self.last_cmd_w = 0.0
        self.last_cmd_rx = 0.0

        self.cargo = 'UNKNOWN'
        self.lift_pos = 'UNKNOWN'
        self.last_error = 'NONE'
        self.last_reason = 'NONE'

        # High-level task state mirrored from ESP32.
        self.next_task_id = 100
        self.task_id = 0
        self.task_type = 'NONE'
        self.task_state = 'IDLE'
        self.task_remaining_deg = 0.0
        self.task_yaw_deg = 0.0
        self.task_reason = 'NONE'
        self.task_wire = ''
        self.task_sent_at = 0.0
        self.task_last_send = 0.0
        self.task_done_seen_at = 0.0
        self.task_clear_sent = False

        self.odom_pub = self.create_publisher(
            Odometry, self.odom_topic, qos_profile_sensor_data)
        self.imu_pub = self.create_publisher(
            Imu, self.imu_topic, qos_profile_sensor_data)
        self.status_pub = self.create_publisher(
            String, '/robot_base/status', 20)
        self.lift_status_pub = self.create_publisher(
            String, '/robot_base/lift_status', 10)
        self.task_feedback_pub = self.create_publisher(
            String, '/robot_base/task_feedback', 20)
        self.raw_rx_pub = self.create_publisher(
            String, '/robot_base/serial_rx', 20)

        self.tf_broadcaster = (
            TransformBroadcaster(self) if self.publish_odom_tf else None
        )

        self.create_subscription(
            Twist, self.cmd_vel_topic, self._on_cmd_vel, 20)
        self.create_subscription(
            String, '/robot_base/diagnostic_cmd',
            self._on_diagnostic_cmd, 20)
        self.create_subscription(
            String, '/robot_base/task_command',
            self._on_task_command, 20)

        # Logs are telemetry, NEVER executable commands. A Nav2 Spin is
        # controlled only via /cmd_vel; explicit /robot_base/task_command
        # remains available for standalone diagnostic SPIN commands.

        self.create_service(
            Trigger, '/robot_base/stop', self._srv_stop)
        self.create_service(
            SetBool, '/robot_base/enable_nav', self._srv_enable_nav)
        self.create_service(
            SetBool, '/robot_base/lift_move', self._srv_lift_move)
        self.create_service(
            Trigger, '/robot_base/lift_arm', self._srv_lift_arm)
        self.create_service(
            Trigger, '/robot_base/lift_confirm_carry',
            self._srv_confirm_carry)
        self.create_service(
            Trigger, '/robot_base/lift_confirm_setdown',
            self._srv_confirm_setdown)

        self.create_timer(0.005, self._serial_tick)
        self.create_timer(0.25, self._heartbeat_tick)
        self.create_timer(0.10, self._nav_handshake_tick)
        self.create_timer(0.05, self._task_tick)
        self.create_timer(0.20, self._sync_tick)
        self.create_timer(0.10, self._status_tick)

        self._try_connect()
        self.nav_tx_thread = threading.Thread(
            target=self._nav_tx_loop,
            name='esp32-nav-20hz',
            daemon=True)
        self.nav_tx_thread.start()
        self.get_logger().info(
            f'NAV sender thread ready port={self.port} baud={self.baud} '
            f'cmd_vel={self.cmd_vel_topic} hz={max(5.0, self.nav_send_hz):.1f}')

    def _param_any(self, names, default):
        for name in names:
            try:
                if self.has_parameter(name):
                    value = self.get_parameter(name).value
                    if value is not None:
                        return value
            except Exception:
                pass
        name = names[0]
        try:
            return self.declare_parameter(name, default).value
        except Exception:
            try:
                return self.get_parameter(name).value
            except Exception:
                return default

    # ---------------- Serial transport ----------------

    def _try_connect(self):
        with self.nav_tx_lock:
            now = time.monotonic()
            if self.ser is not None:
                return
            if now - self.last_connect_try < 1.0:
                return
            self.last_connect_try = now
            try:
                with self.serial_lock:
                    self.ser = serial.Serial(
                        self.port,
                        self.baud,
                        timeout=0,
                        write_timeout=0.05,
                    )
                    self.ser.reset_input_buffer()
                self.connected = True

                # A new serial session must not inherit the previous NAV ACK.
                self.nav_requested = False
                self.nav_enabled = False
                self.nav_pending = True
                self.nav_off_ack = False
                self.nav_last_send = 0.0
                self.nav_request_started = now
                self.cargo = 'UNKNOWN'
                self.lift_pos = 'UNKNOWN'
                self.esp_startup = 'UNKNOWN'
                self.esp_imu_ready = False
                self.esp_lift_verified = False
                self.task_id = 0
                self.task_type = 'NONE'
                self.task_state = 'IDLE'
                self.task_reason = 'NONE'
                self.task_wire = ''
                self.task_sent_at = 0.0
                self.task_last_send = 0.0
                self.task_done_seen_at = 0.0
                self.task_clear_sent = False
                self.last_error = 'NONE'
                self.last_reason = 'SERIAL_CONNECTED_SYNC'
                self.base_fused = False
                self.last_base_rx = 0.0
                self.last_sync_query = 0.0
                self.nav_tx_last_ok = 0.0
                self.nav_tx_max_gap_ms = 0
                self.nav_tx_count = 0
                self.nav_tx_fail_count = 0
                self.nav_tx_gap_over_deadman = 0
                self.first_motion_fault = 'NONE'
                self.esp32_motion_last_fault = 'UNKNOWN'
                self.get_logger().info(
                    f'ESP32 serial connected: {self.port}@{self.baud}')

                # Set a known OFF state before allowing any NAV transmission.
                self._send('MODE NAV OFF')
                self.nav_last_send = now
                self._send('LIFT STATUS')
                self._send('STATUS')
                self._send('TASK STATUS')
            except Exception as exc:
                self._disconnect('CONNECT_' + type(exc).__name__)

    def _disconnect(self, reason: str):
        with self.nav_tx_lock:
            with self.serial_lock:
                if self.ser is not None:
                    try:
                        self.ser.close()
                    except Exception:
                        pass
                self.ser = None
            self.connected = False
            self.nav_requested = False
            self.nav_enabled = False
            self.nav_pending = False
            self.nav_off_ack = False
            self.cargo = 'UNKNOWN'
            self.lift_pos = 'UNKNOWN'
            self.esp_startup = 'UNKNOWN'
            self.esp_imu_ready = False
            self.esp_lift_verified = False
            self.last_error = 'SERIAL_DISCONNECTED'
            self.last_reason = reason
            self.base_fused = False
            self.last_base_rx = 0.0

    def _send(self, line: str) -> bool:
        # LIFT STATUS is a *read-only* query, but the ESP32 firmware handles it
        # after the motion.active command guard.  During MODE NAV ON (or the
        # OFF/ON handover), asking for lift status returns
        # ERR_MOTION_ACTIVE_STOP_FIRST and the Task Manager aborts the mission.
        # Guard this command at the SINGLE serial egress point, including
        # diagnostic callers, not just the periodic synchronisation timer.
        # The NAV lock also serializes the check + write with MODE NAV ON/OFF.
        if line.strip().upper() == 'LIFT STATUS':
            with self.nav_tx_lock:
                if (self.nav_requested or self.nav_enabled or
                        self.nav_pending or not self.nav_off_ack):
                    # Defer until the next periodic sync after NAV OFF ACK.
                    return False
                return self._write_serial(line)
        return self._write_serial(line)

    def _write_serial(self, line: str) -> bool:
        payload = (line.strip() + '\n').encode('ascii', errors='ignore')
        if self.ser is None:
            return False
        try:
            with self.serial_lock:
                port = self.ser
                if port is None:
                    return False
                written = port.write(payload)
                if written != len(payload):
                    raise IOError('PARTIAL_SERIAL_WRITE')
            return True
        except Exception as exc:
            self._disconnect('WRITE_' + type(exc).__name__)
            return False

    def _serial_tick(self):
        if self.ser is None:
            self._try_connect()
            return

        try:
            with self.serial_lock:
                port = self.ser
                if port is None:
                    return
                waiting = port.in_waiting
                chunk = port.read(min(waiting, 2048)) if waiting else b''
            if chunk:
                self.rx_buffer.extend(chunk)
                self.last_rx = time.monotonic()
        except Exception as exc:
            self._disconnect('READ_' + type(exc).__name__)
            return

        while b'\n' in self.rx_buffer:
            raw, _, rest = self.rx_buffer.partition(b'\n')
            self.rx_buffer = bytearray(rest)
            line = raw.decode('ascii', errors='ignore').strip('\r ').strip()
            if line:
                self._handle_serial_line(line)

        # Prevent unbounded garbage accumulation.
        if len(self.rx_buffer) > 4096:
            self.rx_buffer.clear()

    # ---------------- ROS -> ESP32 ----------------

    def _on_cmd_vel(self, msg: Twist):
        v = float(msg.linear.x)
        w = float(msg.angular.z)
        with self.nav_tx_lock:
            if not math.isfinite(v) or not math.isfinite(w):
                self.last_cmd_v = 0.0
                self.last_cmd_w = 0.0
                self.last_cmd_rx = time.monotonic()
                self.last_error = 'CMD_VEL_NONFINITE'
                self.last_reason = 'CMD_VEL_REJECTED'
                return
            self.last_cmd_v = max(-self.max_v, min(self.max_v, v))
            self.last_cmd_w = max(-self.max_w, min(self.max_w, w))
            self.last_cmd_rx = time.monotonic()

    def _nav_tx_loop(self):
        """Keep ESP32 NAV/zero commands alive without waiting for ROS callbacks."""
        period = 1.0 / max(5.0, self.nav_send_hz)
        next_due = time.monotonic() + period
        while not self.nav_tx_stop.is_set():
            delay = next_due - time.monotonic()
            if delay > 0.0 and self.nav_tx_stop.wait(delay):
                return
            if self.nav_tx_stop.is_set():
                return
            try:
                self._nav_tick()
            except Exception as exc:
                # Never silently terminate the periodic NAV sender.
                self.nav_tx_fail_count += 1
                self.get_logger().error(
                    'NAV_TX_EXCEPTION: ' + type(exc).__name__)
            next_due += period
            if next_due < time.monotonic():
                next_due = time.monotonic() + period

    def _nav_tick(self):
        # This callback now runs in the dedicated NAV sender thread.
        # OFF/STOP services share the lock so no late NAV follows STOP.
        with self.nav_tx_lock:
            if not self.connected or not self.nav_enabled:
                return
            age = time.monotonic() - self.last_cmd_rx
            if age <= 0.30:
                v = self.last_cmd_v
                w = self.last_cmd_w
            else:
                # Upstream cmd_vel stale: renew ESP32 deadman with NAV 0 0.
                v = 0.0
                w = 0.0

            if self.task_type == 'SPIN':
                if self.task_state in ('SENT', 'FAULT', 'DONE', 'CLEARING'):
                    v = 0.0
                    w = 0.0

            ok = self._send(f'NAV {v:.6f} {w:.6f}')
            now = time.monotonic()
            if not ok:
                self.nav_tx_fail_count += 1
                return
            if self.nav_tx_last_ok > 0.0:
                gap_ms = int(round((now - self.nav_tx_last_ok) * 1000.0))
                self.nav_tx_max_gap_ms = max(self.nav_tx_max_gap_ms, gap_ms)
                if gap_ms > 400:
                    self.nav_tx_gap_over_deadman += 1
                    self.get_logger().warning(
                        f'NAV_TX_GAP: {gap_ms}ms (>ESP32 400ms deadman)')
            self.nav_tx_last_ok = now
            self.nav_tx_count += 1

    def _heartbeat_tick(self):
        if self.connected:
            self._send('BRIDGE HEARTBEAT')
        else:
            self._try_connect()

    def _nav_handshake_tick(self):
        # Serialize MODE NAV ON/OFF and periodic NAV on the same USB serial
        # transport. A delayed OFF retry must not race a new ON request.
        with self.nav_tx_lock:
            if not self.connected:
                return
            now = time.monotonic()
            if self.nav_requested:
                if self.nav_enabled and not self.nav_pending:
                    return
                if now - self.nav_last_send >= self.nav_retry_s:
                    if self._send('MODE NAV ON'):
                        self.nav_pending = True
                        self.nav_last_send = now
            else:
                if self.nav_off_ack and not self.nav_enabled and not self.nav_pending:
                    return
                if now - self.nav_last_send >= self.nav_retry_s:
                    if self._send('MODE NAV OFF'):
                        self.nav_pending = True
                        self.nav_last_send = now

    def _sync_tick(self):
        if not self.connected:
            return
        now = time.monotonic()
        if now - self.last_sync_query < self.sync_query_s:
            return

        # Query hard state while idle/off or whenever mirrors are incomplete.
        need_sync = (
            not self.nav_enabled or
            self.cargo == 'UNKNOWN' or
            self.lift_pos == 'UNKNOWN' or
            self.esp_startup == 'UNKNOWN'
        )
        if not need_sync:
            return

        self.last_sync_query = now
        self._send('LIFT STATUS')
        self._send('STATUS')
        self._send('TASK STATUS')

    def _task_tick(self):
        if not self.connected or self.task_type != 'SPIN':
            return
        now = time.monotonic()

        if self.task_state == 'SENT':
            if self.task_sent_at <= 0.0:
                self.task_sent_at = now
            if now - self.task_sent_at > self.task_ack_timeout_s:
                self.task_state = 'FAULT'
                self.task_reason = 'ACK_TIMEOUT'
                self.last_error = 'TASK_ACK_TIMEOUT'
                self.last_reason = 'TASK_SPIN_ACK_TIMEOUT'
                self._send('NAV 0 0')
                return
            if self.task_wire and now - self.task_last_send >= self.task_ack_retry_s:
                if self._send(self.task_wire):
                    self.task_last_send = now
            return

        if self.task_state == 'DONE':
            # Do not leave a completed SPIN target latched forever: once Nav2 has
            # stopped publishing a nonzero command for a short period, explicitly
            # clear the completed target so the next linear NAV command can run.
            cmd_age = now - self.last_cmd_rx
            upstream_zero = (
                cmd_age > 0.30 or
                (abs(self.last_cmd_v) <= 1e-4 and abs(self.last_cmd_w) <= 0.005)
            )
            if (upstream_zero and now - self.task_done_seen_at >= 0.20 and
                    not self.task_clear_sent):
                if self._send(f'TASK CLEAR {self.task_id}'):
                    self.task_clear_sent = True
                    self.task_last_send = now
                    self.task_state = 'CLEARING'
            return

        if self.task_state == 'CLEARING':
            # If the clear ACK is lost, repeat it idempotently.
            if now - self.task_last_send >= 0.30:
                if self._send(f'TASK CLEAR {self.task_id}'):
                    self.task_last_send = now

    def _on_diagnostic_cmd(self, msg: String):
        cmd = msg.data.strip()
        if cmd:
            self._send(cmd)

    def _new_task_id(self):
        self.next_task_id += 1
        if self.next_task_id > 2_000_000_000:
            self.next_task_id = 101
        return self.next_task_id

    def _send_spin_task(self, deg: float,
                        max_w: Optional[float] = None,
                        alpha: Optional[float] = None):
        if not math.isfinite(deg) or abs(deg) < 0.5 or abs(deg) > 180.0:
            return False

        max_w = self.task_spin_max_w if max_w is None else float(max_w)
        alpha = self.task_spin_alpha if alpha is None else float(alpha)
        task_id = self._new_task_id()

        self.task_id = task_id
        self.task_type = 'SPIN'
        self.task_state = 'SENT'
        self.task_reason = 'WAIT_ACK'
        self.task_remaining_deg = deg
        self.task_yaw_deg = 0.0

        self.task_wire = (
            f'TASK SPIN {task_id} {deg:.6f} {max_w:.6f} {alpha:.6f}')
        now = time.monotonic()
        self.task_sent_at = now
        self.task_last_send = 0.0
        self.task_done_seen_at = 0.0
        self.task_clear_sent = False

        ok = self._send(self.task_wire)
        if ok:
            self.task_last_send = now
        else:
            self.task_state = 'FAULT'
            self.task_reason = 'SERIAL_SEND_FAILED'
        return ok

    def _on_task_command(self, msg: String):
        text = msg.data.strip()
        if not text:
            return

        # Friendly ROS form:
        #   SPIN -90 0.07 0.08
        parts = text.split()
        if parts and parts[0].upper() == 'SPIN':
            try:
                deg = float(parts[1])
                max_w = float(parts[2]) if len(parts) >= 3 else None
                alpha = float(parts[3]) if len(parts) >= 4 else None
            except (ValueError, IndexError):
                return
            self._send_spin_task(deg, max_w, alpha)
            return

        if parts and parts[0].upper() == 'CANCEL':
            task_id = self.task_id
            if len(parts) >= 2:
                try:
                    task_id = int(parts[1])
                except ValueError:
                    return
            if task_id:
                self._send(f'TASK CANCEL {task_id}')
            return

        # Advanced/raw task protocol.
        if text.upper().startswith('TASK '):
            self._send(text)

    # ---------------- ESP32 -> ROS ----------------

    @staticmethod
    def _is_lift_protocol_line(line: str) -> bool:
        prefixes = (
            'LIFT_', 'STARTUP',
            'OK_LIFT_', 'ERR_LIFT_',
            'OK_SESSION_', 'ERR_SESSION_',
            'OK_HOME_', 'ERR_HOME_',
            'OK_CARGO_', 'ERR_CARGO_',
        )
        return line.startswith(prefixes)

    def _handle_serial_line(self, line: str):
        self.raw_rx_pub.publish(String(data=line))

        # Task Manager consumes the complete lift/startup handshake here. Do
        # not swallow ACKs after updating the bridge mirror.
        if self._is_lift_protocol_line(line):
            self.lift_status_pub.publish(String(data=line))

        if line.startswith('BASE,'):
            self._handle_base(line)
            return

        if line.startswith('TASK_'):
            self._handle_task_feedback(line)
            return

        if line.startswith('OK_NAV_MODE_ON'):
            with self.nav_tx_lock:
                self.nav_enabled = True
                self.nav_off_ack = False
                self.last_error = 'NONE'
                if self.nav_requested:
                    self.nav_pending = False
                    self.last_reason = 'NAV_ON_ACK'
                else:
                    self.nav_pending = True
                    self.last_reason = 'LATE_NAV_ON_ACK_WAIT_OFF'
                    self.nav_last_send = 0.0
            return

        if line.startswith('OK_NAV_MODE_OFF'):
            with self.nav_tx_lock:
                self.nav_enabled = False
                self.nav_off_ack = True
                self.last_error = 'NONE'
                if self.nav_requested:
                    self.nav_pending = True
                    self.last_reason = 'NAV_OFF_ACK_WAIT_ON'
                    self.nav_last_send = 0.0
                else:
                    self.nav_pending = False
                    self.last_reason = 'NAV_OFF_ACK'
            return

        if line.startswith('MOTION_STATUS'):
            # A reported MCU last_fault can predate this bridge session.
            # Keep it separate from the first fault observed live below.
            kv = _kv_tokens(line)
            self.esp32_motion_last_fault = kv.get(
                'last_fault', self.esp32_motion_last_fault)
            return

        if line.startswith('MOTION_STOP'):
            kv = _kv_tokens(line)
            reason = kv.get('reason', 'MOTION_STOP')
            self.last_reason = reason
            if reason.startswith('ERR_'):
                self.last_error = 'MOTION_STOP'
                if self.first_motion_fault == 'NONE':
                    self.first_motion_fault = reason
                    self.get_logger().error('ESP32_FIRST_MOTION_FAULT: ' + reason)
            else:
                self.last_error = 'NONE'
            return

        if line.startswith((
                'ERR_NAV_REST_1S',
                'ERR_NAV_STARTUP_OR_SAFETY_NOT_READY',
                'ERR_NAV_BUSY_OR_SAFE')) and self.nav_requested:
            # These can be transient during the OFF->ON handover. Keep the
            # request pending and retry instead of declaring a false ACK.
            self.nav_enabled = False
            self.nav_pending = True
            self.last_error = 'NONE'
            self.last_reason = line.split()[0]
            return

        if line.startswith('ERR_'):
            self.last_error = line.split()[0]
            self.last_reason = line[:120]
            if (self.first_motion_fault == 'NONE' and
                    self.last_error in ('ERR_NAV_COMMAND_TIMEOUT',
                                        'ERR_NAV_MODE_OFF')):
                self.first_motion_fault = self.last_error
                self.get_logger().error(
                    'ESP32_FIRST_MOTION_FAULT: ' + self.first_motion_fault)
            return

        if line.startswith('OK_LIFT_INPUTS_STABLE'):
            kv = _kv_tokens(line)
            pos = kv.get('position', 'UNKNOWN')
            if pos == 'MIN':
                self.lift_pos = 'BOTTOM_CONFIRMED'
            elif pos == 'MAX':
                self.lift_pos = 'TOP_CONFIRMED'
            else:
                self.lift_pos = 'UNKNOWN'
            return

        if line.startswith('OK_SESSION_EMPTY_MIN_READY'):
            self.cargo = 'EMPTY'
            self.lift_pos = 'BOTTOM_CONFIRMED'
            self.esp_startup = 'READY'
            return

        if line.startswith('OK_SESSION_EMPTY_NEED_LIFT_HOME_DOWN'):
            self.cargo = 'EMPTY'
            return

        if line.startswith('OK_HOME_MIN_READY'):
            self.cargo = 'EMPTY'
            self.lift_pos = 'BOTTOM_CONFIRMED'
            self.esp_startup = 'READY'
            return

        if line.startswith('OK_CARGO_CARRY_CONFIRMED_BY_ORANGEPI'):
            self.cargo = 'CARRY'
            self.lift_pos = 'TOP_CONFIRMED'
            return

        if line.startswith('OK_CARGO_EMPTY_CONFIRMED_BY_ORANGEPI'):
            self.cargo = 'EMPTY'
            self.lift_pos = 'BOTTOM_CONFIRMED'
            return

        if line.startswith('LIFT_STATUS'):
            kv = _kv_tokens(line)
            if 'position' in kv:
                self.lift_pos = kv['position']
            return

        if line.startswith('LIFT_CARGO'):
            kv = _kv_tokens(line)
            if 'mode' in kv:
                self.cargo = kv['mode']
            return

        if line.startswith('LIFT_STOP') or line.startswith('LIFT_RESULT'):
            kv = _kv_tokens(line)
            if 'position' in kv:
                self.lift_pos = kv['position']
            elif kv.get('result') in ('TOP_CONFIRMED', 'BOTTOM_CONFIRMED'):
                self.lift_pos = kv['result']
            if 'cargo' in kv:
                self.cargo = kv['cargo']
            return

        if line.startswith('STARTUP_STATUS') or line.startswith('STARTUP '):
            kv = _kv_tokens(line)
            if 'state' in kv:
                self.esp_startup = kv['state']
            if 'imu_ready' in kv:
                self.esp_imu_ready = kv['imu_ready'] == '1'
            if 'lift_verified' in kv:
                self.esp_lift_verified = kv['lift_verified'] == '1'
            if 'cargo' in kv:
                self.cargo = kv['cargo']
            return

    def _handle_base(self, line: str):
        parts = line.split(',')
        if len(parts) < 13:
            self.base_fused = False
            self.last_error = 'BASE_PARSE'
            self.last_reason = 'FIELDS_' + str(len(parts))
            return

        try:
            # BASE,ms,x,y,yaw,v,w,vL,vR,pwmL,pwmR,mode,fused
            x = float(parts[2])
            y = float(parts[3])
            yaw = float(parts[4])
            v = float(parts[5])
            w = float(parts[6])
            fused = int(parts[12])
        except (ValueError, IndexError):
            self.base_fused = False
            self.last_error = 'BASE_PARSE'
            self.last_reason = 'NUMERIC'
            return

        # Hard rule for this robot:
        # Orange Pi/Nav2/SLAM may consume only the ESP32 fused odometry
        # (encoder translation + IMU yaw/rate). Never fall back to encoder-only
        # pose/yaw when IMU/fusion is unavailable.
        if fused != 1:
            self.base_fused = False
            self.last_error = 'FUSED_ODOM_INVALID'
            self.last_reason = 'BASE_FUSED_0_IMU_OR_FUSION_NOT_READY'
            return

        if not all(math.isfinite(value) for value in (x, y, yaw, v, w)):
            self.base_fused = False
            self.last_error = 'FUSED_ODOM_INVALID'
            self.last_reason = 'BASE_NONFINITE'
            return

        # XY_ONLY_SESSION_ORIGIN_V1
        if not self.session_origin_ready:
            self.session_origin_x = x
            self.session_origin_y = y
            self.session_origin_ready = True

        # Translation-only session origin. Preserve fused yaw.
        x = x - self.session_origin_x
        y = y - self.session_origin_y

        now_ros = self.get_clock().now().to_msg()
        self.last_base_rx = time.monotonic()
        self.connected = True
        self.base_fused = True

        # Clear only errors caused by BASE/fusion validation. Do not hide
        # unrelated motion/task/lift errors just because telemetry is flowing.
        if self.last_error in ('BASE_PARSE', 'FUSED_ODOM_INVALID'):
            self.last_error = 'NONE'
            self.last_reason = 'FUSED_ODOM_OK'

        odom = Odometry()
        odom.header.stamp = now_ros
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x = x
        odom.pose.pose.position.y = y
        qx, qy, qz, qw = _quat_from_yaw(yaw)
        odom.pose.pose.orientation.x = qx
        odom.pose.pose.orientation.y = qy
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x = v
        odom.twist.twist.angular.z = w
        self.odom_pub.publish(odom)

        # MPU6050 gyro Z is already bias-corrected, filtered and in rad/s
        # in ESP32 BASE.w. Only valid fused BASE packets reach this point.
        # Share the same receive timestamp; never re-publish stale samples
        # from a timer. OpenNav consumes only angular_velocity.z.
        imu = Imu()
        imu.header.stamp = now_ros
        imu.header.frame_id = self.imu_frame
        imu.angular_velocity.z = w
        # Firmware does not transmit full orientation, acceleration or X/Y
        # angular rates. The unused vector components are placeholders.
        # ROS Imu convention: -1 = unavailable estimate; all-zero angular
        # covariance = unknown covariance (not a precision claim).
        imu.orientation_covariance[0] = -1.0
        imu.linear_acceleration_covariance[0] = -1.0
        self.imu_pub.publish(imu)

        tf = TransformStamped()
        tf.header.stamp = now_ros
        tf.header.frame_id = self.odom_frame
        tf.child_frame_id = self.base_frame
        tf.transform.translation.x = x
        tf.transform.translation.y = y
        tf.transform.rotation.x = qx
        tf.transform.rotation.y = qy
        tf.transform.rotation.z = qz
        tf.transform.rotation.w = qw
        if self.tf_broadcaster is not None:
            self.tf_broadcaster.sendTransform(tf)

    def _handle_task_feedback(self, line: str):
        self.task_feedback_pub.publish(String(data=line))
        kv = _kv_tokens(line)

        try:
            if 'id' in kv:
                self.task_id = int(kv['id'])
        except ValueError:
            pass

        self.task_type = kv.get('type', self.task_type)
        try:
            self.task_yaw_deg = float(kv.get(
                'yaw_deg', self.task_yaw_deg))
        except ValueError:
            pass
        try:
            self.task_remaining_deg = float(kv.get(
                'remaining_deg', self.task_remaining_deg))
        except ValueError:
            pass

        if line.startswith('TASK_ACK'):
            self.task_state = 'ACKED'
            self.last_error = 'NONE'
            self.task_reason = kv.get('reason', 'ACKED')
        elif line.startswith('TASK_STARTED'):
            self.task_state = 'RUNNING'
        elif line.startswith('TASK_PROGRESS'):
            self.task_state = 'RUNNING'
        elif line.startswith('TASK_DONE'):
            self.task_state = 'DONE'
            self.task_done_seen_at = time.monotonic()
            self.task_clear_sent = False
        elif line.startswith('TASK_CLEARED'):
            self.task_state = 'IDLE'
            self.task_type = 'NONE'
            self.task_reason = kv.get('reason', 'CLEARED')
            self.task_wire = ''
            self.task_sent_at = 0.0
            self.task_last_send = 0.0
            self.task_done_seen_at = 0.0
            self.task_clear_sent = False
        elif line.startswith('TASK_FAULT'):
            self.task_state = 'FAULT'
            self.last_error = 'TASK_FAULT'
        elif line.startswith('TASK_STOPPED'):
            self.task_state = 'STOPPED'
        elif line.startswith('TASK_STATUS'):
            state = kv.get('state')
            if state == 'IDLE':
                self.task_state = 'IDLE'
                self.task_type = 'NONE'
                self.task_wire = ''
                self.task_clear_sent = False
            elif state:
                self.task_state = state

        if 'reason' in kv:
            self.task_reason = kv['reason']
            if self.task_state == 'FAULT':
                self.last_reason = kv['reason']

    # ---------------- Status ----------------

    def _status_tick(self):
        if self.last_base_rx > 0.0:
            base_age_ms = int(
                (time.monotonic() - self.last_base_rx) * 1000.0)
        else:
            base_age_ms = -1

        connected = int(
            self.ser is not None and
            (self.last_rx == 0.0 or
             time.monotonic() - self.last_rx < 2.0)
        )

        status = (
            f'connected={connected} '
            f'session_id={self.session_id} '
            f'fresh_session=1 '
            f'nav={int(self.nav_enabled)} '
            f'pending={int(self.nav_pending)} '
            f'base_age_ms={base_age_ms} '
            f'origin_ready={int(self.session_origin_ready)} '
            f'fused_odom={int(self.base_fused)} '
            f'cargo={self.cargo} '
            f'lift_pos={self.lift_pos} '
            f'nav_off_ack={int(self.nav_off_ack)} '
            f'esp_startup={self.esp_startup} '
            f'imu_ready={int(self.esp_imu_ready)} '
            f'lift_verified={int(self.esp_lift_verified)} '
            f'error={self.last_error} '
            f'reason={self.last_reason} '
            f'task_id={self.task_id} '
            f'task_type={self.task_type} '
            f'task_state={self.task_state} '
            f'task_yaw_deg={self.task_yaw_deg:+.2f} '
            f'task_remaining_deg={self.task_remaining_deg:+.2f} '
            f'task_reason={self.task_reason} '
            f'nav_tx_count={self.nav_tx_count} '
            f'nav_tx_max_gap_ms={self.nav_tx_max_gap_ms} '
            f'nav_tx_fail_count={self.nav_tx_fail_count} '
            f'nav_tx_gap_over_deadman={self.nav_tx_gap_over_deadman} '
            f'nav_tx_last_ok_age_ms='
            f'{int((time.monotonic() - self.nav_tx_last_ok)*1000) if self.nav_tx_last_ok > 0 else -1} '
            f'first_motion_fault={self.first_motion_fault} '
            f'esp32_motion_last_fault={self.esp32_motion_last_fault}'
        )
        self.status_pub.publish(String(data=status))

    # ---------------- Services ----------------

    def _srv_stop(self, request, response):
        with self.nav_tx_lock:
            # Disable the NAV sender BEFORE writing STOP. No late NAV packet
            # can re-enable motion between STOP and MODE NAV OFF.
            self.nav_requested = False
            self.nav_enabled = False
            self.nav_pending = True
            self.nav_off_ack = False
            self.nav_last_send = 0.0
            ok = self._send('STOP')
            if self.task_id and self.task_state in (
                    'SENT', 'ACKED', 'RUNNING'):
                self._send(f'TASK CANCEL {self.task_id}')
        response.success = bool(ok)
        response.message = 'STOP sent' if ok else 'serial unavailable'
        return response

    def _srv_enable_nav(self, request, response):
        desired = bool(request.data)
        with self.nav_tx_lock:
            if not self.connected or self.ser is None:
                response.success = False
                response.message = 'serial unavailable'
                return response

            if desired:
                base_age = (time.monotonic() - self.last_base_rx
                            if self.last_base_rx > 0.0 else 999.0)
                authorized_pose = (
                    (self.cargo == 'EMPTY' and
                     self.lift_pos == 'BOTTOM_CONFIRMED') or
                    (self.cargo == 'CARRY' and
                     self.lift_pos == 'TOP_CONFIRMED')
                )
                if not self.base_fused:
                    response.success = False
                    response.message = 'NAV ON blocked: fused odometry not ready'
                    return response
                if base_age > 1.5:
                    response.success = False
                    response.message = 'NAV ON blocked: fused BASE telemetry stale'
                    return response
                if not authorized_pose:
                    response.success = False
                    response.message = (
                        'NAV ON blocked: cargo/lift not authorized '
                        f'cargo={self.cargo} lift_pos={self.lift_pos}')
                    return response

            self.nav_requested = desired
            self.nav_pending = True
            self.nav_request_started = time.monotonic()
            self.nav_last_send = 0.0
            if desired:
                self.nav_off_ack = False
                self.nav_tx_last_ok = 0.0
                self.nav_tx_max_gap_ms = 0
                self.nav_tx_count = 0
                self.nav_tx_fail_count = 0
                self.nav_tx_gap_over_deadman = 0
                self.first_motion_fault = 'NONE'
            else:
                self.nav_enabled = False
                self.nav_off_ack = False

            cmd = 'MODE NAV ON' if desired else 'MODE NAV OFF'
            ok = self._send(cmd)
            if ok:
                self.nav_last_send = time.monotonic()

        response.success = bool(ok)
        response.message = (
            ('NAV ON request accepted; waiting ESP32 ACK' if desired
             else 'NAV OFF request accepted; waiting ESP32 ACK')
            if ok else 'serial unavailable'
        )
        return response

    def _srv_lift_move(self, request, response):
        cmd = 'LIFT UP MAX' if request.data else 'LIFT DOWN MAX'
        ok = self._send(cmd)
        response.success = bool(ok)
        response.message = cmd if ok else 'serial unavailable'
        return response

    def _srv_lift_arm(self, request, response):
        ok = self._send('LIFT ARM')
        response.success = bool(ok)
        response.message = 'LIFT ARM sent' if ok else 'serial unavailable'
        return response

    def _srv_confirm_carry(self, request, response):
        ok = self._send('CARGO PICKED')
        response.success = bool(ok)
        response.message = 'CARGO PICKED sent' if ok else 'serial unavailable'
        return response

    def _srv_confirm_setdown(self, request, response):
        ok = self._send('CARGO EMPTY')
        response.success = bool(ok)
        response.message = 'CARGO EMPTY sent' if ok else 'serial unavailable'
        return response

    def destroy_node(self):
        self.nav_tx_stop.set()
        if (self.nav_tx_thread is not None and
                self.nav_tx_thread.is_alive()):
            self.nav_tx_thread.join(timeout=1.0)
        with self.nav_tx_lock:
            self.nav_enabled = False
            self.nav_requested = False
            try:
                if self.ser is not None:
                    self._send('NAV 0 0')
                    self._send('MODE NAV OFF')
            except Exception:
                pass
            with self.serial_lock:
                if self.ser is not None:
                    try:
                        self.ser.close()
                    except Exception:
                        pass
                self.ser = None
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = Esp32Nav2Bridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
