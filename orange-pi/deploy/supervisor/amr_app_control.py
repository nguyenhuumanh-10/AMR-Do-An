"""Select supervised START at boot, or fall back to autonomous operation."""

from concurrent.futures import ThreadPoolExecutor
import json
import math
import os
from pathlib import Path
import socket
import time
import uuid

from amr_auto_start import EXPECTED_NODES, claim_start, start_gate


LINE_LIMIT = 4096
STOP_TIMEOUT = 5.0
STATUS_MAX_AGE = 1.5


def fields(text):
    return dict(part.split('=', 1) for part in text.split() if '=' in part)


def feedback_executor(subscriptions):
    from rclpy.executors import SingleThreadedExecutor, await_or_execute

    if not hasattr(SingleThreadedExecutor, '_execute_subscription'):
        # Newer rclpy dispatches MessageInfo based on callback arity.
        return SingleThreadedExecutor()

    class HumbleFeedbackExecutor(SingleThreadedExecutor):
        def _take_subscription(self, sub):
            if sub not in subscriptions:
                return super()._take_subscription(sub)
            with sub.handle:
                return sub.handle.take_message(sub.msg_type, sub.raw)

        async def _execute_subscription(self, sub, taken):
            if sub not in subscriptions:
                await super()._execute_subscription(sub, taken)
            elif taken is not None:
                message, info = taken
                await await_or_execute(sub.callback, message, info)

    return HumbleFeedbackExecutor()


def feedback_time(info, now, since_ns=1):
    """Convert a local DDS publisher timestamp to the supervisor clock."""
    timestamp = info.get('source_timestamp', 0) if info else 0
    if not isinstance(timestamp, int) or timestamp < since_ns:
        return -math.inf
    age = (time.time_ns() - timestamp) / 1_000_000_000
    return now - age if 0 <= age <= STATUS_MAX_AGE else -math.inf


class BootState:
    """Preserve group ownership and each session's automatic start and STOP."""

    def __init__(self, directory, boot_id, now, timeout):
        self.directory = directory
        self.path = directory / 'boot-state.json'
        if self.path.is_symlink():
            raise RuntimeError('Control journal cannot be a symlink')
        previous = json.loads(self.path.read_text()) if self.path.exists() else {}
        if previous.get('boot_id') == boot_id:
            self.data = previous
            # The previous release began autonomously when app supervision was
            # enabled. During a same-boot upgrade keep that decision.
            if 'boot_mode' not in self.data:
                self.update(boot_mode='FALLBACK', deadline=now)
            elif self.data['boot_mode'] not in ('WAITING', 'APP', 'FALLBACK'):
                raise ValueError('Invalid saved AMR boot mode')
        else:
            self.data = {
                'boot_id': boot_id, 'task_session_id': uuid.uuid4().hex,
                'boot_mode': 'WAITING', 'deadline': now + timeout,
                'pid': None, 'launching': False,
            }
            self.update()

    def choose(self, now, app_ready=False):
        if self.data['boot_mode'] == 'WAITING':
            if now >= self.data['deadline']:
                self.update(boot_mode='FALLBACK')
            elif app_ready:
                self.update(boot_mode='APP')
        return self.data['boot_mode']

    @property
    def start_latch(self):
        return self.directory / ('start-' + self.data['task_session_id'])

    @property
    def stop_latch(self):
        return self.directory / ('stop-' + self.data['task_session_id'])

    def update(self, **changes):
        new = {**self.data, **changes}
        temporary = self.path.with_suffix('.tmp')
        flags = os.O_WRONLY | os.O_CREAT | os.O_TRUNC | getattr(os, 'O_NOFOLLOW', 0)
        fd = os.open(temporary, flags, 0o600)
        with os.fdopen(fd, 'w', encoding='utf-8') as output:
            json.dump(new, output)
            output.flush()
            os.fsync(output.fileno())
        temporary.replace(self.path)
        self.data = new

    def hold(self):
        with start_gate(self.stop_latch):
            fd = os.open(
                self.stop_latch,
                os.O_WRONLY | os.O_CREAT | getattr(os, 'O_NOFOLLOW', 0),
                0o600,
            )
            try:
                os.write(fd, b'STOP\n')
                os.fsync(fd)
            finally:
                os.close(fd)


class StopEvidence:
    """Accept independent, current wheel and lift feedback after STOP."""

    def __init__(self, now, generation, source_since):
        self.since = now
        self.source_since = time.time_ns()
        self.odom_since = source_since
        self.generation = generation
        self.stop_ack = False
        self.stop_ack_at = -math.inf
        self.nav_off_at = -math.inf
        self.lift_quiet_at = -math.inf
        self.wheels_quiet_since = None
        self.wheels_at = -math.inf

    def serial(self, line, published_at):
        command = line.split(maxsplit=1)[0] if line else ''
        if command == 'OK_STOP':
            self.stop_ack = True
            self.stop_ack_at = published_at
            self.nav_off_at = self.lift_quiet_at = -math.inf
        elif command == 'OK_NAV_MODE_OFF' and self.stop_ack and published_at > self.stop_ack_at:
            self.nav_off_at = published_at
        elif command == 'OK_NAV_MODE_ON':
            self.stop_ack = False
            self.stop_ack_at = self.nav_off_at = self.lift_quiet_at = -math.inf
        elif command == 'LIFT_STATUS' and self.nav_off_at > self.since:
            values = fields(line)
            quiet = values.get('active') == '0' and values.get('motor_enabled') == '0'
            self.lift_quiet_at = published_at if quiet and published_at > self.nav_off_at else -math.inf

    def wheels(self, forward, yaw, now):
        if now <= self.wheels_at:
            return
        if abs(forward) <= 0.01 and abs(yaw) <= 0.03:
            if self.wheels_quiet_since is None or now - self.wheels_at > 0.5:
                self.wheels_quiet_since = now
        else:
            self.wheels_quiet_since = None
        self.wheels_at = now

    def verified(self, base, base_at, now):
        try:
            base_age = int(base.get('base_age_ms', '-1'))
        except ValueError:
            return False
        generation = (base.get('session_id'), base.get('serial_generation'))
        return bool(
            self.generation[0] and generation == self.generation
            and self.stop_ack and self.since < self.stop_ack_at < self.nav_off_at
            and base_at >= self.nav_off_at and now - base_at <= STATUS_MAX_AGE
            and base.get('connected') == '1'
            and base.get('nav') == '0' and base.get('pending') == '0'
            and base.get('nav_off_ack') == '1'
            and base.get('fused_odom') == '1' and 0 <= base_age <= 500
            and self.lift_quiet_at > self.nav_off_at and now - self.lift_quiet_at <= 2.0
            and self.wheels_quiet_since is not None
            and now - self.wheels_at <= 0.5
            and self.wheels_at - max(self.wheels_quiet_since, self.stop_ack_at) >= 0.25
        )


class RosSession:
    def __init__(self):
        import rclpy
        from nav_msgs.msg import Odometry
        from rclpy.qos import qos_profile_sensor_data
        from rclpy.signals import SignalHandlerOptions
        from std_msgs.msg import String
        from std_srvs.srv import Trigger

        self.rclpy = rclpy
        self.trigger = Trigger
        rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
        self.node = rclpy.create_node('amr_app_supervisor')
        self.clients = {
            'start': self.node.create_client(Trigger, '/robot_task/start'),
            'stop': self.node.create_client(Trigger, '/robot_task/stop'),
            'base_stop': self.node.create_client(Trigger, '/robot_base/stop'),
        }
        self.node.create_subscription(String, '/robot_task/status', self._task, 10)
        base = self.node.create_subscription(String, '/robot_base/status', self._base, 20)
        serial = self.node.create_subscription(String, '/robot_base/serial_rx', self._serial, 20)
        self.node.create_subscription(Odometry, '/wheel/odom', self._wheel, qos_profile_sensor_data)
        self.executor = feedback_executor((base, serial))
        self.executor.add_node(self.node)
        self.clear()

    def clear(self):
        self.task = {}
        self.base = {}
        self.task_at = self.base_at = -math.inf
        self.base_evidence_at = -math.inf
        self.stop = None

    def _task(self, message):
        try:
            data = json.loads(message.data)
        except ValueError:
            return
        if isinstance(data, dict):
            self.task, self.task_at = data, time.monotonic()

    def _base(self, message, info):
        previous = self.generation()
        self.base, self.base_at = fields(message.data), time.monotonic()
        self.base_evidence_at = feedback_time(info, self.base_at)
        if self.stop and (
            self.generation() != previous or self.base.get('connected') != '1'
            or (self.base_evidence_at >= self.stop.nav_off_at > self.stop.since
                and self.base.get('nav_off_ack') != '1')
        ):
            # Require a new STOP after reconnect instead of inheriting UART ACKs.
            self.stop = None

    def _serial(self, message, info):
        if self.stop:
            published_at = feedback_time(info, time.monotonic(), self.stop.source_since)
            if published_at > self.stop.since:
                self.stop.serial(message.data, published_at)

    def _wheel(self, message):
        if self.stop is None:
            return
        stamp = message.header.stamp
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        age_ns = self.node.get_clock().now().nanoseconds - stamp_ns
        if stamp_ns < self.stop.odom_since or not 0 <= age_ns <= 500_000_000:
            return
        velocity = message.twist.twist
        observed_at = time.monotonic() - age_ns / 1_000_000_000
        self.stop.wheels(velocity.linear.x, velocity.angular.z, observed_at)

    def generation(self):
        return self.base.get('session_id'), self.base.get('serial_generation')

    def task_fresh(self, now):
        return now - self.task_at <= STATUS_MAX_AGE

    def empty(self, now):
        return (
            now - self.base_at <= STATUS_MAX_AGE and self.base.get('connected') == '1'
            and self.base.get('cargo') == 'EMPTY'
            and self.base.get('lift_pos') == 'BOTTOM_CONFIRMED'
        )

    def active_mission_nodes(self):
        return EXPECTED_NODES.intersection(
            name for name, ns in self.node.get_node_names_and_namespaces() if ns == '/'
        )

    def start_blocker(self, now, *, allow_top_home=False):
        if not self.clients['start'].service_is_ready():
            return 'Chưa thấy dịch vụ /robot_task/start.'
        if not self.task_fresh(now):
            return 'Đang chờ dữ liệu mới từ /robot_task/status.'
        missing = EXPECTED_NODES - self.active_mission_nodes()
        if missing:
            names = ', '.join(sorted(missing)[:3])
            return f'Chờ {len(missing)}/{len(EXPECTED_NODES)} node ROS 2: {names}.'
        if self.task.get('startup_lift_phase') in ('FAULT', 'LOAD_UNVERIFIED'):
            return 'Pi báo lỗi khi khởi tạo cơ cấu nâng hoặc chưa xác minh tải.'
        if self.task.get('state') != 'IDLE' or self.task.get('startup_start_received'):
            return 'Task Manager đã nhận START hoặc chưa về trạng thái IDLE.'
        if now - self.base_at > STATUS_MAX_AGE or self.base.get('connected') != '1':
            return 'Đang chờ trạng thái mới từ Bridge ESP32.'
        lift = self.base.get('lift_pos')
        cargo = self.base.get('cargo')
        if allow_top_home and lift == 'TOP_CONFIRMED':
            # START initiates homing here. Task Manager still verifies MIN before movement.
            if (self.base.get('nav') != '0' or self.base.get('nav_off_ack') != '1'
                    or self.base.get('pending') != '0' or self.base.get('error') not in ('', 'NONE')):
                return 'Đang chờ ESP32 báo NAV OFF và cơ cấu không lỗi.'
            if (self.task.get('carrying') is not False
                    or cargo not in ('UNKNOWN', 'EMPTY', 'CARRY')):
                return 'Pi chưa cho chạy với trạng thái tải hiện tại.'
            return None
        if lift != 'BOTTOM_CONFIRMED':
            return 'Đang chờ xác nhận bàn nâng ở vị trí dưới.'
        if cargo not in ('UNKNOWN', 'EMPTY'):
            return 'Pi chưa cho chạy với trạng thái tải hiện tại.'
        return None

    def start_ready(self, now, *, allow_top_home=False):
        return self.start_blocker(now, allow_top_home=allow_top_home) is None

    def top_home_needs_confirmation(self):
        return self.base.get('lift_pos') == 'TOP_CONFIRMED' and self.base.get('cargo') != 'EMPTY'

    def call(self, name, now):
        client = self.clients[name]
        if not client.service_is_ready():
            return None
        if name != 'start':
            self.stop = StopEvidence(now, self.generation(), self.node.get_clock().now().nanoseconds)
        return client.call_async(self.trigger.Request())

    def verified(self, now):
        return self.stop is not None and self.stop.verified(self.base, self.base_evidence_at, now)

    def spin(self):
        self.executor.spin_once(timeout_sec=0)

    def close(self):
        self.executor.shutdown()
        self.node.destroy_node()
        self.rclpy.try_shutdown()


class AppControl:
    def __init__(self, supervisor, wait_timeout=120.0):
        self.supervisor = supervisor
        self.wait_timeout = wait_timeout
        self.directory = Path.home() / '.ros' / 'amr-control'
        self.path = self.directory / 'control.sock'
        self.boot = self.ros = self.worker = None
        self.phase = 'WAITING'
        self.error = ''
        self.next_launch = 0.0
        self.stop_deadline = 0.0
        self.stop_retry_at = 0.0
        self.stop_confirmed = False
        self.stop_empty_confirmed = False
        self.dispatch = None
        self.cleanup_job = None
        self.reset_check_until = 0.0
        self.graph_clear_since = None
        self.client = None
        self.results = {}

    @property
    def boot_mode(self):
        return self.boot.data['boot_mode']

    @property
    def task_session_id(self):
        return self.boot.data['task_session_id']

    def commands(self, now):
        if self.boot_mode == 'WAITING':
            return []
        commands = (
            ['STOP'] if self.supervisor.child is not None and self.cleanup_job is None
            and self.phase not in ('STOPPING', 'RESETTING') else []
        )
        if (
            self.boot_mode == 'APP' and self.phase == 'READY'
            and self.supervisor.child is not None and self.cleanup_job is None
            and not self.boot.stop_latch.exists() and not self.boot.start_latch.exists()
            and self.ros.start_ready(now, allow_top_home=True)
        ):
            commands.append('START')
        if (
            self.phase in ('STOPPED', 'FAULT') and self.supervisor.child is None
            and self.cleanup_job is None and self.boot.stop_latch.exists()
            and (self.boot_mode == 'APP' or self.stop_empty_confirmed)
            and not self.ros.active_mission_nodes()
        ):
            commands.append('RESET')
        return commands

    def state(self, now):
        commands = self.commands(now)
        blocker = None
        if self.boot_mode == 'APP' and self.phase in ('STARTING', 'READY') and 'START' not in commands:
            blocker = self.ros.start_blocker(now, allow_top_home=True)
        return {
            'boot_mode': self.boot_mode, 'task_session_id': self.task_session_id,
            'phase': self.phase, 'commands': commands, 'start_blocker': blocker,
            'start_empty_confirmation_required': (
                'START' in commands and self.ros.top_home_needs_confirmation()
            ),
            'error': self.error,
            'stop_verified': self.stop_confirmed or self.ros.verified(now),
            'remaining_s': max(0, math.ceil(self.boot.data['deadline'] - now))
            if self.boot_mode == 'WAITING' else 0,
        }

    def choose(self, now, app_ready=False):
        previous = self.boot_mode
        selected = self.boot.choose(now, app_ready)
        if previous != selected:
            self.phase = 'STARTING'
            self.supervisor.log('AMR_BOOT_MODE=' + selected)

    def start_group(self, now):
        import subprocess

        env = os.environ.copy()
        # Start the original launch from amr_ws. Keep START ownership here,
        # so the original autonomous helper cannot race a remote STOP.
        env.pop('AMR_AUTO_START_LATCH', None)
        self.stop_confirmed = self.stop_empty_confirmed = False
        self.ros.clear()
        self.boot.update(launching=True)
        try:
            self.supervisor.child = subprocess.Popen(
                self.supervisor.command, start_new_session=True, env=env)
        except OSError as exc:
            self.boot.update(launching=False)
            self.phase = 'FAULT'
            self.error = str(exc)
            self.next_launch = now + self.supervisor.restart_delay
            return
        self.boot.update(pid=self.supervisor.child.pid, launching=False)
        self.phase, self.error = 'STARTING', ''
        self.supervisor.log('SESSION_START ' + self.task_session_id)

    def dispatch_stop(self, name, now):
        future = self.ros.call(name, now)
        if future is None and name != 'base_stop':
            name = 'base_stop'
            future = self.ros.call(name, now)
        self.dispatch = (name, future, now + 1.5) if future is not None else None
        self.stop_retry_at = now + 0.5

    def dispatch_start(self, now):
        with start_gate(self.boot.stop_latch):
            if self.boot.stop_latch.exists() or not claim_start(self.boot.start_latch):
                return 'Phiên hiện tại đã giữ STOP hoặc đã START'
            future = self.ros.call('start', now)
        if future is None:
            self.boot.hold()
            self.phase = 'FAULT'
            self.error = 'Service START đã mất.'
            return self.error
        self.dispatch = ('start', future, now + 3.0)
        self.phase, self.error = 'STARTING', ''
        return None

    def tick_dispatch(self, now):
        if self.dispatch is None:
            return
        name, future, deadline = self.dispatch
        if not future.done() and now < deadline:
            return
        self.dispatch = None
        try:
            response = future.result() if future.done() else None
        except Exception:
            response = None
        if name == 'start':
            if response is None or not response.success:
                self.boot.hold()
                self.phase = 'FAULT'
                self.error = ('Chưa xác minh kết quả START.'
                              if response is None else response.message)
                self.stop_deadline = now + STOP_TIMEOUT
                self.dispatch_stop('stop', now)
            return
        if (response is None or not response.success) and name != 'base_stop':
            self.dispatch_stop('base_stop', now)

    def cleanup_group(self):
        if self.cleanup_job is None and self.supervisor.child is not None:
            self.cleanup_job = self.worker.submit(self.supervisor.cleanup, self.supervisor.child)

    def begin_graph_check(self, now):
        self.reset_check_until = now + 10.0
        self.graph_clear_since = None

    def tick_reset(self, now):
        """Require the old process group and its DDS roster to be gone."""
        if self.ros.active_mission_nodes():
            self.graph_clear_since = None
        elif self.graph_clear_since is None:
            self.graph_clear_since = now
        elif now - self.graph_clear_since >= 0.35:
            self.reset_check_until = 0.0
            self.boot.update(task_session_id=uuid.uuid4().hex)
            self.start_group(now)
            return
        if now >= self.reset_check_until:
            self.reset_check_until = 0.0
            self.phase = 'FAULT'
            self.error = 'RESET bị giữ: các node phiên cũ vẫn xuất hiện trong ROS.'

    def tick_group(self, now):
        if self.boot_mode == 'WAITING':
            return
        if self.cleanup_job is not None:
            if not self.cleanup_job.done():
                return
            cleaned = self.cleanup_job.result()
            self.cleanup_job = None
            if not cleaned:
                raise RuntimeError('Cannot clean previous AMR process group')
            self.supervisor.child = None
            self.boot.update(pid=None)
            self.ros.clear()
            self.dispatch = None
            if self.phase == 'RESETTING':
                self.begin_graph_check(now)
            elif self.boot.stop_latch.exists():
                self.phase = 'STOPPED' if self.stop_confirmed else 'FAULT'
                self.error = (
                    '' if self.stop_confirmed else
                    'Các launch robot đã tắt. Chưa xác minh dừng từ ESP32.'
                )
            else:
                self.phase = 'STARTING'
                self.next_launch = now + self.supervisor.restart_delay
            return
        if self.phase == 'RESETTING' and self.reset_check_until:
            self.tick_reset(now)
            return
        if self.supervisor.child is None:
            if not self.boot.stop_latch.exists() and now >= self.next_launch:
                self.start_group(now)
            return
        if self.supervisor.child.poll() is not None:
            if self.boot_mode == 'APP':
                self.boot.hold()
            self.phase = 'FAULT'
            self.error = 'Nhóm ROS đã thoát.'
            self.cleanup_group()

    def tick_telemetry(self, now):
        held = self.boot.stop_latch.exists()
        if (held and self.supervisor.child is not None and self.cleanup_job is None
                and self.phase in ('STOPPING', 'FAULT') and self.stop_deadline > 0):
            if self.ros.verified(now):
                self.stop_confirmed = True
                self.stop_empty_confirmed = self.ros.empty(now)
                self.cleanup_group()
                return
            if now >= self.stop_deadline:
                self.error = 'Đã yêu cầu STOP, đang tắt các launch robot.'
                self.cleanup_group()
                return
        if (
            held and self.phase in ('STOPPING', 'FAULT')
            and self.dispatch is None and now < self.stop_deadline and now >= self.stop_retry_at
            and (self.ros.stop is None or (
                not self.ros.stop.stop_ack
                and now - self.ros.stop.since >= 1.5
            ))
        ):
            self.dispatch_stop('base_stop', now)

        if (held or self.supervisor.child is None or self.cleanup_job is not None
                or not self.ros.task_fresh(now)):
            return
        task = self.ros.task
        own_phase = task.get('state')
        if own_phase == 'IDLE' and task.get('startup_lift_phase') not in ('FAULT', 'LOAD_UNVERIFIED'):
            if task.get('startup_start_received') or self.boot.start_latch.exists():
                self.phase = 'STARTING'
            elif self.ros.start_ready(now, allow_top_home=self.boot_mode == 'APP'):
                self.phase = 'READY'
                if self.boot_mode == 'FALLBACK':
                    self.dispatch_start(now)
        elif own_phase in ('FAULT', 'COMPLETE') or task.get('startup_lift_phase') in ('FAULT', 'LOAD_UNVERIFIED'):
            self.phase = 'COMPLETE' if own_phase == 'COMPLETE' else 'FAULT'
            self.error = '' if self.phase == 'COMPLETE' else 'Robot báo lỗi nhiệm vụ hoặc cơ cấu nâng'
        elif own_phase:
            self.phase, self.error = 'RUNNING', ''

    def request(self, data, now):
        command, request_id = data.get('command'), data.get('request_id')
        reply = {'request_id': request_id, 'command': command}
        peer = (data.get('client_id'), data.get('connection_id'))
        if self.client is None or peer != self.client:
            return {**reply, 'status': 'ERROR', 'message': 'Thiết bị chưa có quyền điều khiển'}
        if not isinstance(request_id, str) or not 1 <= len(request_id) <= 128:
            return {**reply, 'status': 'ERROR', 'message': 'request_id không hợp lệ'}
        key = (self.client[0], request_id)
        signature = (command, data.get('task_session_id'), data.get('home_confirmed') is True,
                     data.get('empty_confirmed') is True)
        previous = self.results.get(key)
        if previous is not None:
            if previous[0] == signature:
                return previous[1]
            return {**reply, 'status': 'ERROR', 'message': 'request_id đã được dùng'}
        if signature[1] != self.task_session_id or command not in self.commands(now):
            return {**reply, 'status': 'ERROR', 'message': 'Lệnh chưa khả dụng trong phiên hiện tại'}
        if command == 'RESET' and not signature[2]:
            return {**reply, 'status': 'ERROR', 'message': 'Cần xác nhận robot ở HOME'}
        if command == 'START':
            if self.ros.top_home_needs_confirmation() and not signature[3]:
                return {**reply, 'status': 'ERROR', 'message': 'Cần xác nhận robot ở HOME và bàn nâng trống'}
            failure = self.dispatch_start(now)
            if failure:
                return {**reply, 'status': 'ERROR', 'message': failure}
        elif command == 'STOP':
            self.boot.hold()
            self.stop_confirmed = self.stop_empty_confirmed = False
            self.phase, self.error = 'STOPPING', ''
            self.reset_check_until = 0.0
            self.stop_deadline = now + STOP_TIMEOUT
            self.dispatch_stop('stop', now)
        elif command == 'RESET':
            self.phase, self.error = 'RESETTING', ''
            self.dispatch = None
            if self.supervisor.child is not None:
                self.cleanup_group()
            else:
                self.begin_graph_check(now)
        accepted = {**reply, 'status': 'ACCEPTED', 'message': 'Đã tiếp nhận ' + command}
        if len(self.results) >= 256:
            self.results.pop(next(iter(self.results)))
        self.results[key] = (signature, accepted)
        return accepted

    def serve(self, server):
        try:
            peer, _ = server.accept()
        except TimeoutError:
            return
        with peer:
            peer.settimeout(0.04)
            try:
                with peer.makefile('rb') as stream:
                    line = stream.readline(LINE_LIMIT + 1)
                if len(line) > LINE_LIMIT or not line.endswith(b'\n'):
                    return
                query = json.loads(line)
                if not isinstance(query, dict) or not isinstance(query.get('data', {}), dict):
                    return
                op, data = query.get('op'), query.get('data', {})
                now = time.monotonic()
                response = {}
                if op == 'app_ready':
                    client = (data.get('client_id'), data.get('connection_id'))
                    response['authorized'] = all(
                        isinstance(part, str) and 1 <= len(part) <= 128 for part in client)
                    if response['authorized']:
                        self.client = client
                self.choose(now, app_ready=response.get('authorized') is True)
                if op == 'request':
                    response['reply'] = self.request(data, now)
                response['state'] = self.state(now)
                peer.sendall(json.dumps(response, allow_nan=False).encode('utf-8') + b'\n')
            except (ValueError, OSError, RecursionError):
                return

    def run(self):
        directory = self.directory
        directory.mkdir(mode=0o700, parents=True, exist_ok=True)
        if directory.is_symlink() or directory.stat().st_uid != os.getuid():
            raise RuntimeError('Unsafe local AMR control directory')
        directory.chmod(0o700)
        self.path.unlink(missing_ok=True)
        boot_id = Path('/proc/sys/kernel/random/boot_id').read_text().strip()
        self.ros = RosSession()
        try:
            with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as server:
                server.bind(str(self.path))
                self.path.chmod(0o600)
                server.listen(8)
                server.settimeout(0.015)
                self.boot = BootState(directory, boot_id, time.monotonic(), self.wait_timeout)
                previous_pid = self.boot.data['pid']
                if self.boot.data['launching'] or (
                    previous_pid is not None and self.supervisor.live_group(previous_pid)
                ):
                    raise RuntimeError('Previous AMR process group may still be active')
                self.boot.update(pid=None)
                if self.boot_mode == 'APP' and self.boot.start_latch.exists():
                    self.boot.hold()
                if self.boot.stop_latch.exists():
                    self.phase = 'FAULT'
                    self.error = 'Robot đang giữ STOP từ phiên trước.'
                elif self.boot_mode != 'WAITING':
                    self.phase = 'STARTING'
                with ThreadPoolExecutor(max_workers=1) as self.worker:
                    while not self.supervisor.stop_requested:
                        now = time.monotonic()
                        self.choose(now)
                        for _ in range(8):
                            self.ros.spin()
                        self.tick_group(now)
                        self.tick_dispatch(now)
                        self.tick_telemetry(now)
                        self.serve(server)
        finally:
            self.path.unlink(missing_ok=True)
            if self.supervisor.child is not None:
                future = self.ros.call('base_stop', time.monotonic())
                deadline = time.monotonic() + 0.5
                if future is not None:
                    while not future.done() and time.monotonic() < deadline:
                        self.ros.spin()
                        time.sleep(0.01)
                if self.supervisor.cleanup(self.supervisor.child):
                    self.boot.update(pid=None)
                    self.supervisor.child = None
            self.ros.close()
        return 0
