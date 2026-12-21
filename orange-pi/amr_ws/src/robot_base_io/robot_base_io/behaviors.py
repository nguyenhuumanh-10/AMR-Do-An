"""ESP32 bridge status, lift actuator acknowledgement and motion health.

Methods moved unchanged from the 2026-11-15 amr_ws task source.
No additional ROS node or velocity publisher is created by this file.
"""

import json
import math
import time
from std_msgs.msg import String
from std_srvs.srv import Trigger, SetBool


class BaseIOBehaviorMixin:

    def on_wheel_odom(self, msg):
        # The Bridge must publish the gyro-priority BASE yaw here.
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w*q.z + q.x*q.y),
                         1.0 - 2.0 * (q.y*q.y + q.z*q.z))
        w = float(msg.twist.twist.angular.z)
        v = float(msg.twist.twist.linear.x)
        if (not all(math.isfinite(v) for v in
                    (q.x,q.y,q.z,q.w,yaw,w,v)) or
                abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1.0)>0.10):
            self.wheel_odom_stopped_since = None
            return
        now = time.monotonic()
        # Preserve a continuous measured-stop interval for stationary LiDAR
        # acquisition only. Same stop limits as warehouse placement; no new
        # motor or action gate. A gap in feedback invalidates that interval.
        previous = self.wheel_odom_seen_at
        since = getattr(self, 'wheel_odom_stopped_since', None)
        if abs(v) <= .010 and abs(w) <= .020:
            if since is None or not 0.0 <= now-previous <= .35:
                self.wheel_odom_stopped_since = now
        else:
            self.wheel_odom_stopped_since = None
        self.wheel_odom_seen_at = now
        self.wheel_odom_yaw = yaw
        self.wheel_odom_w = w
        self.wheel_odom_v = v


    def on_bridge_status(self, msg):
        parts = {}

        for field in msg.data.split():
            if '=' in field:
                k, v = field.split('=', 1)
                parts[k] = v

        self.bridge_connected = (
            parts.get('connected') == '1'
        )

        self.nav_ready = (
            self.bridge_connected
            and parts.get('nav') == '1'
            and parts.get('pending') == '0'
        )

        self.bridge_error = parts.get(
            'error', 'UNKNOWN'
        )
        self.bridge_cargo = parts.get('cargo', 'UNKNOWN')
        self.bridge_lift_pos = parts.get('lift_pos', 'UNKNOWN')
        self.bridge_nav_off_ack = parts.get('nav_off_ack') == '1'
        if self.nav_ready:
            self.nav_enable_requested = False

        try:
            self.bridge_base_age_ms = int(
                parts.get('base_age_ms', -1)
            )
        except ValueError:
            self.bridge_base_age_ms = -1

        self.status_time = time.monotonic()
        if self.state in ('WAIT_PICK_REAR_AND_NAV', 'WAIT_REAR_AND_NAV'):
            self.try_start_straight_exit()
        elif (self.state in ('WAIT_LIFT_UP_ARM', 'WAIT_LIFT_DOWN_ARM')
              and self.bridge_nav_off_ack and not self.nav_ready):
            # Start the lift on the actual NAV-OFF status callback. The tick
            # remains a fallback if a service was not ready at this instant.
            self.on_lift_step(None, Trigger.Response())


    def check_motion_health(self, docking=False):
        now = time.monotonic()

        if (
            now - self.status_time > 2.0
            or not self.bridge_connected
            or self.bridge_base_age_ms > 1500
        ):
            # Diagnostic only: distinguish Bridge callback starvation from
            # serial disconnect / BASE frame age. Keep the original fault
            # decision exactly unchanged; never navigate on stale odometry.
            self.emit('ESP32_STATUS_STALE_DIAG: status_age_s=%.3f '
                      'connected=%d base_age_ms=%d nav_ready=%d' % (
                          now - self.status_time, int(self.bridge_connected),
                          self.bridge_base_age_ms, int(self.nav_ready)))
            self.fail('ESP32 status/BASE stale')
            return False

        if self.bridge_error not in ('NONE', ''):
            self.fail(
                'ESP32 bridge error: ' + self.bridge_error
            )
            return False

        if not self.nav_ready:
            self.fail('ESP32 NAV unexpectedly lost')
            return False

        expect = ('CARRY', 'TOP_CONFIRMED') if self.carrying else (
            'EMPTY', 'BOTTOM_CONFIRMED'
        )
        if (self.bridge_cargo, self.bridge_lift_pos) != expect:
            self.fail('Cargo/limit invalid during motion')
            return False

        # OpenNav / ScanGuard own sensor freshness. The mission's hardware
        # health check must not abort a motion for transient scan-time TF.
        return True


    def on_lift_status(self, msg):
        line = msg.data
        self.handle_startup_lift_feedback(line)
        lift_states = (
            'LIFT_UP_ARMING', 'LIFT_DOWN_ARMING',
            'LIFT_UP_ACTIVE', 'LIFT_DOWN_ACTIVE',
            'WAIT_CARRY_ACK', 'WAIT_SETDOWN_ACK',
        )
        if self.state not in lift_states:
            return

        if line.startswith(('ERR_LIFT', 'ERR_CARGO_', 'ERR_HOME_')):
            self.fail('ESP32 lift error: ' + line)
            return

        if self.state in ('LIFT_UP_ARMING', 'LIFT_DOWN_ARMING'):
            if line.startswith('OK_LIFT_ARM'):
                lift_up = self.state == 'LIFT_UP_ARMING'
                self.lift_started = False
                self.transition('LIFT_UP_ACTIVE' if lift_up else 'LIFT_DOWN_ACTIVE',
                                'ARM ACK; waiting for limit-switch stroke')
                self.lift_command_started_at = time.monotonic()
                future = self.bridge_lift_cli.call_async(
                    SetBool.Request(data=lift_up)
                )
                future.add_done_callback(self.on_lift_command_response)
            return

        if self.state in ('LIFT_UP_ACTIVE', 'LIFT_DOWN_ACTIVE'):
            lift_up = self.state == 'LIFT_UP_ACTIVE'
            direction = 'UP' if lift_up else 'DOWN'
            action = 'PICKUP' if lift_up else 'DROP'
            expected_position = 'TOP_CONFIRMED' if lift_up else 'BOTTOM_CONFIRMED'
            if line.startswith('LIFT_START'):
                fields = self.lift_fields(line)
                if fields.get('direction') != direction or fields.get('kind') != 'MAX_TIMED':
                    self.fail('Unexpected lift START: ' + line)
                    return
                self.lift_started = True
                return
            if line.startswith('LIFT_STOP'):
                fields = self.lift_fields(line)
                reason = 'TOP_EXTERNAL_NC' if lift_up else 'BOTTOM_EXTERNAL_NC'
                if (fields.get('reason') != reason or
                    fields.get('position') != expected_position or
                    fields.get('direction') != direction):
                    self.fail('Lift stopped abnormally: ' + line)
                return  # STOP by itself is NOT proof of completion.
            if not line.startswith('LIFT_RESULT '):
                return
            fields = self.lift_fields(line)
            if (not self.lift_started or fields.get('action') != action or
                fields.get('result') != expected_position):
                self.fail('Lift RESULT not confirmed: ' + line)
                return
            self.lift_started = False
            self.lift_request_pending = False
            self.transition('WAIT_CARRY_ACK' if lift_up else 'WAIT_SETDOWN_ACK',
                            'Physical limit reached; waiting Orange Pi cargo assertion ACK')
            self.lift_command_started_at = time.monotonic()
            cli = self.bridge_carry_cli if lift_up else self.bridge_setdown_cli
            if not cli.service_is_ready():
                self.fail('Cargo-state service unavailable')
                return
            future = cli.call_async(Trigger.Request())
            future.add_done_callback(self.on_lift_command_response)
            return

        if self.state == 'WAIT_CARRY_ACK' and line.startswith('OK_CARGO_CARRY_CONFIRMED_BY_ORANGEPI'):
            # The position is inferred from the switch, NOT a physical load sensor.
            self.lift_command_started_at = time.monotonic()
            self.transition('WAIT_PICK_CONFIRM', 'Lift TOP; assuming successful pickup')
            result = self.on_confirm_pick(None, Trigger.Response())
            if not result.success and self.state != 'FAULT':
                self.fail('Pickup bookkeeping rejected: ' + result.message)

        elif self.state == 'WAIT_SETDOWN_ACK' and line.startswith('OK_CARGO_EMPTY_CONFIRMED_BY_ORANGEPI'):
            self.transition('WAIT_DROP_CONFIRM', 'Lift BOTTOM; assuming pallet set down')
            result = self.on_confirm_drop(None, Trigger.Response())
            if not result.success and self.state != 'FAULT':
                self.fail('Drop bookkeeping rejected: ' + result.message)


    @staticmethod
    def lift_fields(line):
        return dict(field.split('=', 1) for field in line.split()[1:]
                    if '=' in field)


    def send_startup_lift_command(self, command, next_phase):
        self.diag_cmd_pub.publish(String(data=command))
        self.startup_phase = next_phase
        self.startup_command_time = time.monotonic()
        self.emit('STARTUP_LIFT: sent ' + command)


    def startup_lift_tick(self, now):
        """After START: NAV OFF, assert empty, home to MIN, then start survey."""
        if (self.state != 'IDLE'
                or not bool(self.params('startup_auto_empty_enabled'))
                or not self.startup_start_requested):
            return
        if self.startup_phase == 'READY':
            # Do not ask the operator to press START again. The original mission
            # validation is reused after the physical MIN/EMPTY confirmation;
            # it is intentionally NOT used to gate the initial START request.
            result = self._start_mission_after_lift(None, Trigger.Response())
            if result.success:
                self.startup_start_requested = False
                self.startup_mission_wait_reason = ''
                self.emit('STARTUP_MIN_CONFIRMED: mission NAV enable requested; survey next')
            elif result.message != self.startup_mission_wait_reason:
                self.startup_mission_wait_reason = result.message
                self.emit('STARTUP_MISSION_WAIT: ' + result.message)
            return
        if self.startup_phase in ('FAULT', 'LOAD_UNVERIFIED'):
            return
        if self.startup_phase == 'WAIT_LINK':
            # Lift homing is done NAV OFF and must NOT depend on fused BASE:
            # ESP32 may only begin publishing BASE after the user's START.
            if not (self.bridge_connected
                    and now - self.status_time < 2.0):
                return
            # The existing bridge service is authoritative for MODE NAV OFF;
            # do NOT publish raw NAV commands or add a second driver.
            if not self.bridge_nav_off_ack:
                if not self.startup_nav_off_requested:
                    if self.bridge_nav_off_cli.service_is_ready():
                        self.startup_nav_off_requested = True
                        self.startup_nav_off_requested_at = now
                        future = self.bridge_nav_off_cli.call_async(
                            SetBool.Request(data=False))
                        future.add_done_callback(self.on_startup_nav_off_response)
                        self.emit('STARTUP_AUTO: requesting NAV OFF')
                elif now - self.startup_nav_off_requested_at > 5.0:
                    self.startup_phase = 'FAULT'
                    self.startup_error = 'NAV_OFF_ACK_TIMEOUT'
                    self.emit('STARTUP_AUTO_FAULT: NAV OFF timeout')
                return
            self.startup_nav_off_requested = False
            if self.nav_ready or self.bridge_error not in ('NONE', ''):
                return
            if self.bridge_cargo in ('PICK_PENDING', 'DROP_PENDING', 'FAULT'):
                self.startup_phase = 'LOAD_UNVERIFIED'
                self.startup_error = 'CARGO_NOT_EMPTY_ON_BOOT'
                self.emit('STARTUP_AUTO_BLOCKED: cargo is not EMPTY')
                return
            if self.bridge_lift_pos == 'TOP_CONFIRMED' and not bool(
                    self.params('startup_auto_home_from_top')):
                # A limit switch does not reveal whether a pallet is loaded.
                # No automatic lowering after a possible mid-mission power loss.
                self.startup_phase = 'LOAD_UNVERIFIED'
                self.startup_error = 'TOP_CANNOT_PROVE_UNLOADED'
                self.emit('STARTUP_AUTO_BLOCKED: TOP cannot prove no cargo')
                return
            # LIFT STATUS may report UNKNOWN while the lift is between its
            # physical limit switches. Do not block the user-authorized demo
            # SESSION EMPTY handshake on that mirror value: the ESP32 decides
            # whether HOME DOWN is required and MIN is verified before NAV ON.
            if self.bridge_lift_pos not in (
                    'BOTTOM_CONFIRMED', 'TOP_CONFIRMED', 'UNKNOWN'):
                return
            if self.bridge_cargo == 'EMPTY' and self.bridge_lift_pos == 'BOTTOM_CONFIRMED':
                self.startup_phase = 'READY'
                self.emit('STARTUP_AUTO_READY: EMPTY + MIN already confirmed')
                return
            if self.bridge_cargo not in ('UNKNOWN', 'EMPTY', 'CARRY'):
                return
            # Demo assumption is explicitly configured. BOTTOM limit is real;
            # EMPTY is a software session assertion, not a weight measurement.
            if self.bridge_cargo == 'CARRY':
                self.emit('STARTUP_DEMO_ASSUME_EMPTY: previous CARRY state; operator declared empty session')
            # An explicit START for a new EMPTY demo session may supersede
            # stale CARRY bookkeeping retained by a still-running ESP32.
            # The ordinary SESSION EMPTY command keeps its original interlock.
            session_cmd = ('SESSION EMPTY DEMO START' if self.bridge_cargo == 'CARRY'
                           else 'SESSION EMPTY')
            self.send_startup_lift_command(session_cmd, 'WAIT_SESSION_REPLY')
            return
        if self.startup_phase == 'HOME_NEEDED':
            if not bool(self.params('startup_auto_home_from_top')):
                self.startup_phase = 'LOAD_UNVERIFIED'
                self.startup_error = 'HOME_AT_TOP_REQUIRES_KNOWN_EMPTY_SETUP'
                self.emit('STARTUP_AUTO_BLOCKED: HOME at TOP not authorized')
                return
            if self.bridge_nav_off_ack and not self.nav_ready:
                self.send_startup_lift_command('LIFT HOME DOWN', 'WAIT_HOME_RESULT')
            return
        timeout = 10.0 if self.startup_phase in ('WAIT_HOME_RESULT', 'WAIT_HOME_READY') else 4.0
        if now - self.startup_command_time > timeout:
            self.startup_phase = 'FAULT'
            self.startup_error = 'Startup lift ACK / home completion timeout'
            self.stop_motion()
            if self.bridge_stop_cli.service_is_ready():
                self.bridge_stop_cli.call_async(Trigger.Request())
            self.emit('STARTUP_AUTO_FAULT: ' + self.startup_error)


    def on_startup_nav_off_response(self, future):
        """A successful service call is NOT the MCU ACK; status must confirm."""
        try:
            result = future.result()
            if not result.success:
                raise RuntimeError(result.message)
        except Exception as exc:
            if self.state == 'IDLE' and self.startup_phase == 'WAIT_LINK':
                self.startup_phase = 'FAULT'
                self.startup_error = 'NAV_OFF_SERVICE_FAILED: ' + str(exc)
                self.emit('STARTUP_AUTO_FAULT: ' + self.startup_error)


    def handle_startup_lift_feedback(self, line):
        if self.state != 'IDLE':
            return
        if line.startswith(('ERR_SESSION_', 'ERR_HOME_')) and self.startup_phase != 'READY':
            self.startup_phase = 'FAULT'
            self.startup_error = line
            self.emit('STARTUP_LIFT_FAULT: ' + line)
            return
        if self.startup_phase == 'WAIT_SESSION_REPLY':
            if line == 'OK_SESSION_EMPTY_MIN_READY':
                self.startup_phase = 'READY'
                self.emit('STARTUP_LIFT: MIN already confirmed, no actuator motion')
            elif line == 'OK_SESSION_EMPTY_NEED_LIFT_HOME_DOWN':
                self.startup_phase = 'HOME_NEEDED'
                self.startup_command_time = time.monotonic()
                self.emit('STARTUP_LIFT: Orange Pi requesting HOME to MIN')
        elif self.startup_phase == 'WAIT_HOME_RESULT':
            if line.startswith('LIFT_RESULT '):
                f = self.lift_fields(line)
                if f.get('action') == 'HOME':
                    if f.get('result') == 'BOTTOM_CONFIRMED':
                        self.startup_phase = 'WAIT_HOME_READY'
                        self.startup_command_time = time.monotonic()
                    else:
                        self.startup_phase = 'FAULT'
                        self.startup_error = line
                        self.emit('STARTUP_LIFT_FAULT: ' + line)
        elif self.startup_phase == 'WAIT_HOME_READY' and line == 'OK_HOME_MIN_READY':
            self.startup_phase = 'READY'
            self.emit('STARTUP_LIFT: HOME reached MIN, mission may start')


    def on_guard_front(self, msg):
        """Single source of forward scan coverage: the existing Scan Guard.

        The minimum external radial distance is used as a conservative lower
        bound for a forward corridor with |y|<=half_width. Never count missing
        rays or reflections inside the robot as evidence of free space.
        """
        try:
            info = json.loads(msg.data)
            valid = (info.get('motion_enabled') is True
                     and info.get('geometry_verified') is True
                     and info.get('scan_recent') is True
                     and info.get('front_coverage_valid') is True)
            nearest = info.get('nearest_external_center_m')
            if valid and isinstance(nearest, (float, int)) and math.isfinite(nearest):
                w = float(self.params('front_corridor_half_width_m'))
                edge = float(self.params('front_edge_x_m'))
                clearance = math.sqrt(max(0.0, float(nearest)**2-w**2))-edge
                self.guard_front_clear_m = max(0.0, clearance)
                self.guard_front_valid = True
                self.guard_front_at = time.monotonic()
            else:
                self.guard_front_valid = False
                self.guard_front_clear_m = None
        except (ValueError, TypeError, KeyError, OverflowError):
            self.guard_front_valid = False
            self.guard_front_clear_m = None


    def on_lift_step(self, req, resp):
        # Automatically invoked from tick; the Trigger service is kept for compatibility.
        lift_up = self.state == 'WAIT_LIFT_UP_ARM'
        if self.state not in ('WAIT_LIFT_UP_ARM', 'WAIT_LIFT_DOWN_ARM'):
            resp.success = False
            resp.message = 'Not at lift stage'
            return resp
        if not self.params('motion_enabled'):
            resp.success = False
            resp.message = 'motion_enabled=false'
            return resp
        expected = ('EMPTY', 'BOTTOM_CONFIRMED') if lift_up else (
            'CARRY', 'TOP_CONFIRMED'
        )
        if (
            not self.bridge_connected or self.nav_ready
            or not self.bridge_nav_off_ack
            or (self.bridge_cargo, self.bridge_lift_pos) != expected
        ):
            resp.success = False
            resp.message = 'NAV OFF ACK and proper cargo/limit state required'
            return resp
        if (
            not self.bridge_lift_cli.service_is_ready()
            or self.lift_request_pending
        ):
            resp.success = False
            resp.message = 'Lift service unavailable or request pending'
            return resp

        self.lift_request_pending = True
        self.lift_started = False
        self.lift_command_started_at = time.monotonic()
        self.transition('LIFT_UP_ACTIVE' if lift_up else 'LIFT_DOWN_ACTIVE',
                        'Orange Pi commanded MAX stroke; waiting LIFT_RESULT')
        future = self.bridge_lift_cli.call_async(SetBool.Request(data=lift_up))
        future.add_done_callback(self.on_lift_command_response)
        resp.success = True
        resp.message = 'Lift MAX request sent; wait for LIFT_START and LIFT_RESULT'
        return resp


    def on_lift_command_response(self, future):
        if self.state == 'FAULT':
            return
        try:
            result = future.result()
            if not result.success:
                self.fail('Lift command rejected: ' + result.message)
        except Exception as exc:
            self.fail('Lift service transport failed: ' + str(exc))


    def request_nav_enable(self):
        if self.nav_ready or self.nav_enable_requested:
            return
        if not self.bridge_nav_on_cli.service_is_ready():
            self.fail('NAV enable service unavailable')
            return
        self.nav_enable_requested = True
        self.nav_enable_requested_at = time.monotonic()
        future = self.bridge_nav_on_cli.call_async(SetBool.Request(data=True))
        future.add_done_callback(self.on_nav_enable_response)


    def on_nav_enable_response(self, future):
        if self.state == 'FAULT':
            return
        try:
            result = future.result()
            if not result.success:
                self.fail('NAV enable rejected: ' + result.message)
        except Exception as exc:
            self.fail('NAV enable service failed: ' + str(exc))
