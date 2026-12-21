#!/usr/bin/env python3
import math
import re
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster
from std_msgs.msg import String
from std_srvs.srv import Trigger


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def quat_from_yaw(yaw):
    return 0.0, 0.0, math.sin(0.5 * yaw), math.cos(0.5 * yaw)


class IekfOdomNode(Node):
    """
    Shadow IEKF for a differential-drive AMR.

    State:
      [x, y, yaw, vx_world, vy_world, w, gyro_bias]

    Inputs parsed from ESP32 BASE telemetry:
      vL, vR       : measured wheel linear velocities
      w_gyro       : IMU gyro Z rate already sent by ESP32 in BASE

    Important:
      - New session origin: x=0, y=0; preserve initial fused yaw.
      - ESP32 fused yaw (integrated, calibrated MPU6050) is a direct heading
        measurement in every update, not just the initial heading.
      - Encoder mean speed constrains translation. Differential encoder yaw
        NEVER overrides IMU heading or trains gyro bias during motion.
      - Repeated IEKF updates do NOT reuse ESP32 fused x/y pose.
      - /wheel/odom is subscribed for diagnostics only, never as a measurement.
      - This node does NOT publish TF by design in shadow mode.
    """

    def __init__(self):
        super().__init__('robot_iekf_odom')

        self.declare_parameter('serial_rx_topic', '/robot_base/serial_rx')
        self.declare_parameter('reference_odom_topic', '/wheel/odom')
        self.declare_parameter('output_odom_topic', '/iekf/odom')
        self.declare_parameter('status_topic', '/iekf/status')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_footprint')
        # Reset XY for a fresh robot/SLAM session; never force yaw to zero.
        self.declare_parameter('reset_xy_on_start', True)
        # ACTIVE_IEKF_TF_V1: IEKF owns odom->base_link.
        self.declare_parameter('publish_tf', False)
        self.declare_parameter('track_m', 0.250)
        self.declare_parameter('max_dt_s', 0.20)
        self.declare_parameter('iterations', 4)

        # Measurement noise, 1-sigma.
        self.declare_parameter('sigma_wheel_v_mps', 0.012)
        self.declare_parameter('sigma_nonholonomic_mps', 0.010)
        self.declare_parameter('sigma_gyro_rps', 0.020)
        # IMU heading is already bias-calibrated and integrated by ESP32.
        # This binds filter yaw to the physically observed heading rather than
        # uncalibrated differential wheel yaw (which can differ substantially).
        self.declare_parameter('sigma_imu_yaw_rad', 0.012)

        # Continuous-ish process noise tuning.
        self.declare_parameter('q_pos', 0.002)
        self.declare_parameter('q_yaw', 0.004)
        self.declare_parameter('q_vel', 0.040)
        self.declare_parameter('q_w', 0.080)
        self.declare_parameter('q_bias', 0.004)

        self.track = float(self.get_parameter('track_m').value)
        self.max_dt = float(self.get_parameter('max_dt_s').value)
        self.iters = max(1, int(self.get_parameter('iterations').value))
        self.reset_xy_on_start = bool(self.get_parameter('reset_xy_on_start').value)

        self.x = np.zeros(7, dtype=float)
        self.P = np.diag([
            0.02**2, 0.02**2, math.radians(2.0)**2,
            0.03**2, 0.03**2, 0.08**2, 0.04**2
        ])
        self.initialized = False
        self.imu_yaw_session_origin = None
        self.last_esp_ms = None
        self.last_rx_mono = 0.0

        self.ref = None
        self.ref_stamp_mono = 0.0
        self.last_status = 0.0

        serial_topic = str(self.get_parameter('serial_rx_topic').value)
        ref_topic = str(self.get_parameter('reference_odom_topic').value)
        out_topic = str(self.get_parameter('output_odom_topic').value)
        status_topic = str(self.get_parameter('status_topic').value)

        self.pub = self.create_publisher(Odometry, out_topic, qos_profile_sensor_data)
        self.status_pub = self.create_publisher(String, status_topic, 10)
        self.publish_tf = bool(self.get_parameter('publish_tf').value)
        self.tf_broadcaster = (
            TransformBroadcaster(self) if self.publish_tf else None
        )

        self.create_subscription(String, serial_topic, self.on_serial, 50)
        self.create_subscription(Odometry, ref_topic, self.on_reference, qos_profile_sensor_data)
        self.create_service(Trigger, '/robot_iekf/reset_session', self.on_reset_session)

        self.get_logger().info(
            'IEKF started: BASE vL/vR + gyro -> %s; reference=%s; TF=%s'
            % (out_topic, ref_topic, 'ACTIVE' if self.publish_tf else 'SHADOW')
        )

    def on_reset_session(self, request, response):
        """Rebase XY and heading using the first incoming calibrated IMU yaw."""
        self.initialized = False
        self.imu_yaw_session_origin = None
        self.last_esp_ms = None
        self.last_rx_mono = 0.0
        self.x = np.zeros(7, dtype=float)
        self.P = np.diag([
            0.02**2, 0.02**2, math.radians(2.0)**2,
            0.03**2, 0.03**2, 0.08**2, 0.04**2
        ])
        self.ref = None
        self.ref_stamp_mono = 0.0
        self.last_status = 0.0
        self.get_logger().info('IEKF_NEW_SESSION_RESET: X=0 Y=0 yaw=0 relative to IMU')
        response.success = True
        response.message = 'IEKF will reinitialize at the next fresh BASE packet'
        return response

    def on_reference(self, msg):
        q = msg.pose.pose.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(siny, cosy)
        self.ref = (
            float(msg.pose.pose.position.x),
            float(msg.pose.pose.position.y),
            yaw,
        )
        self.ref_stamp_mono = time.monotonic()

    @staticmethod
    def parse_base(line):
        # BASE,ms,x,y,yaw,v,w,vL,vR,pwmL,pwmR,mode,fused
        parts = line.strip().split(',')
        if len(parts) < 13 or parts[0] != 'BASE':
            return None
        try:
            return {
                'ms': int(parts[1]),
                'x_fused': float(parts[2]),
                'y_fused': float(parts[3]),
                'yaw_fused': float(parts[4]),
                'v_fused': float(parts[5]),
                'gyro_w': float(parts[6]),
                'vL': float(parts[7]),
                'vR': float(parts[8]),
                'fused': int(parts[12]),
            }
        except (ValueError, IndexError):
            return None

    def on_serial(self, msg):
        m = self.parse_base(msg.data)
        if m is None or m['fused'] != 1:
            return

        vals = (m['gyro_w'], m['vL'], m['vR'], m['yaw_fused'])
        if not all(math.isfinite(v) for v in vals):
            return

        now_mono = time.monotonic()
        self.last_rx_mono = now_mono

        if not self.initialized:
            # Relative session heading zero, not an absolute global heading.
            self.imu_yaw_session_origin = wrap(m['yaw_fused'])
            x0 = 0.0 if self.reset_xy_on_start else m['x_fused']
            y0 = 0.0 if self.reset_xy_on_start else m['y_fused']
            self.x[:] = [
                x0, y0, 0.0,
                m['v_fused'],
                0.0,
                m['gyro_w'], 0.0
            ]
            self.last_esp_ms = m['ms']
            self.initialized = True
            self.get_logger().info(
                'IEKF_SESSION_ORIGIN: x=%.3f y=%.3f yaw=%.3fdeg; '
                'esp32_xy=(%.3f,%.3f); reset_xy_on_start=%s'
                % (x0, y0, math.degrees(self.x[2]),
                   m['x_fused'], m['y_fused'], self.reset_xy_on_start)
            )
            self.publish(m)
            return

        dt_ms = (m['ms'] - self.last_esp_ms) & 0xFFFFFFFF
        self.last_esp_ms = m['ms']
        dt = dt_ms * 0.001
        if not (0.001 <= dt <= self.max_dt):
            # Telemetry gap/restart: don't integrate a huge jump.
            return

        self.predict(dt)
        self.update(m)
        self.publish(m)

    def predict(self, dt):
        # State: x,y,yaw,vx,vy,w,bg
        x = self.x.copy()
        x[0] += x[3] * dt
        x[1] += x[4] * dt
        x[2] = wrap(x[2] + x[5] * dt)

        F = np.eye(7)
        F[0, 3] = dt
        F[1, 4] = dt
        F[2, 5] = dt

        q_pos = float(self.get_parameter('q_pos').value)
        q_yaw = float(self.get_parameter('q_yaw').value)
        q_vel = float(self.get_parameter('q_vel').value)
        q_w = float(self.get_parameter('q_w').value)
        q_bias = float(self.get_parameter('q_bias').value)

        Q = np.diag([
            (q_pos * dt)**2,
            (q_pos * dt)**2,
            (q_yaw * dt)**2,
            (q_vel * math.sqrt(dt))**2,
            (q_vel * math.sqrt(dt))**2,
            (q_w * math.sqrt(dt))**2,
            (q_bias * math.sqrt(dt))**2,
        ])

        self.x = x
        self.P = F @ self.P @ F.T + Q
        self.P = 0.5 * (self.P + self.P.T)

    def h_and_H(self, state):
        yaw, vx, vy, w, bg = state[2], state[3], state[4], state[5], state[6]
        c, s = math.cos(yaw), math.sin(yaw)

        # Nonlinear world-velocity -> body-velocity transform.
        v_forward = c * vx + s * vy
        v_lateral = -s * vx + c * vy

        h = np.array([
            v_forward,       # mean encoder forward speed
            v_lateral,       # nonholonomic constraint = 0
            w + bg,          # measured IMU yaw rate
            wrap(yaw),       # measured absolute IMU yaw in odom
        ], dtype=float)

        H = np.zeros((4, 7), dtype=float)

        H[0, 2] = -s * vx + c * vy
        H[0, 3] = c
        H[0, 4] = s

        H[1, 2] = -c * vx - s * vy
        H[1, 3] = -s
        H[1, 4] = c

        H[2, 5] = 1.0
        H[2, 6] = 1.0

        H[3, 2] = 1.0  # direct IMU yaw observation; NOT encoder yaw-rate

        return h, H

    def update(self, m):
        # Encoder displacement is reliable for forward travel, but the
        # *difference* of wheel velocities must not dictate yaw for this AMR:
        # wheel CPR, slip and wheel-ground friction can differ significantly.
        v_enc = 0.5 * (m['vL'] + m['vR'])
        gyro_w = m['gyro_w']
        imu_yaw = wrap(m['yaw_fused'] - self.imu_yaw_session_origin)

        sigma_v = float(self.get_parameter('sigma_wheel_v_mps').value)
        sigma_lat = float(self.get_parameter('sigma_nonholonomic_mps').value)
        sigma_gyro = float(self.get_parameter('sigma_gyro_rps').value)
        sigma_yaw = float(self.get_parameter('sigma_imu_yaw_rad').value)
        if not (0.002 <= sigma_yaw <= 0.25):
            raise ValueError('sigma_imu_yaw_rad out of range')

        z = np.array([v_enc, 0.0, gyro_w, imu_yaw], dtype=float)
        R = np.diag([sigma_v**2, sigma_lat**2, sigma_gyro**2, sigma_yaw**2])

        x_pred = self.x.copy()
        P_pred = self.P.copy()
        xi = x_pred.copy()

        # Iterated EKF measurement update; yaw residuals are angular,
        # therefore wrap the innovation around +/-pi at EVERY iteration.
        H_last = None
        K_last = None
        for _ in range(self.iters):
            h, H = self.h_and_H(xi)
            residual = z - h
            residual[3] = wrap(residual[3])
            linearization_offset = xi - x_pred
            linearization_offset[2] = wrap(linearization_offset[2])
            innovation = residual + H @ linearization_offset

            S = H @ P_pred @ H.T + R
            try:
                K = np.linalg.solve(S.T, (P_pred @ H.T).T).T
            except np.linalg.LinAlgError:
                return

            x_next = x_pred + K @ innovation
            x_next[2] = wrap(x_next[2])

            # Angle-aware convergence check avoids falsely treating wrap
            # at +/-pi as a multi-radian filter divergence.
            diff = x_next - xi
            diff[2] = wrap(diff[2])
            if np.linalg.norm(diff) < 1e-7:
                xi = x_next
                H_last, K_last = H, K
                break

            xi = x_next
            H_last, K_last = H, K

        if H_last is None or K_last is None:
            return

        I = np.eye(7)
        A = I - K_last @ H_last
        self.P = A @ P_pred @ A.T + K_last @ R @ K_last.T
        self.P = 0.5 * (self.P + self.P.T)
        self.x = xi

    def publish(self, m):
        msg = Odometry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = str(self.get_parameter('odom_frame').value)
        msg.child_frame_id = str(self.get_parameter('base_frame').value)

        msg.pose.pose.position.x = float(self.x[0])
        msg.pose.pose.position.y = float(self.x[1])
        qx, qy, qz, qw = quat_from_yaw(float(self.x[2]))
        msg.pose.pose.orientation.x = qx
        msg.pose.pose.orientation.y = qy
        msg.pose.pose.orientation.z = qz
        msg.pose.pose.orientation.w = qw

        c, s = math.cos(self.x[2]), math.sin(self.x[2])
        v_body = c * self.x[3] + s * self.x[4]
        v_lat = -s * self.x[3] + c * self.x[4]
        msg.twist.twist.linear.x = float(v_body)
        msg.twist.twist.linear.y = float(v_lat)
        msg.twist.twist.angular.z = float(self.x[5])

        # Pose covariance: x,y,yaw. Other 2D-unused dimensions set large.
        pc = [0.0] * 36
        pc[0] = float(self.P[0, 0])
        pc[7] = float(self.P[1, 1])
        pc[14] = 1e3
        pc[21] = 1e3
        pc[28] = 1e3
        pc[35] = float(self.P[2, 2])
        msg.pose.covariance = pc

        tc = [0.0] * 36
        tc[0] = float(max(self.P[3, 3], 1e-6))
        tc[7] = float(max(self.P[4, 4], 1e-6))
        tc[14] = 1e3
        tc[21] = 1e3
        tc[28] = 1e3
        tc[35] = float(max(self.P[5, 5], 1e-6))
        msg.twist.covariance = tc

        self.pub.publish(msg)

        # ACTIVE_IEKF_TF_V1: same state/stamp as /iekf/odom.
        if self.tf_broadcaster is not None:
            tf = TransformStamped()
            tf.header.stamp = msg.header.stamp
            tf.header.frame_id = msg.header.frame_id
            tf.child_frame_id = msg.child_frame_id
            tf.transform.translation.x = float(self.x[0])
            tf.transform.translation.y = float(self.x[1])
            tf.transform.translation.z = 0.0
            tf.transform.rotation.x = qx
            tf.transform.rotation.y = qy
            tf.transform.rotation.z = qz
            tf.transform.rotation.w = qw
            self.tf_broadcaster.sendTransform(tf)

        now = time.monotonic()
        if now - self.last_status >= 0.5:
            self.last_status = now
            parts = [
                'ready=1',
                'mode=%s' % ('ACTIVE_TF' if self.publish_tf else 'SHADOW'),
                'x=%.4f' % self.x[0],
                'y=%.4f' % self.x[1],
                'yaw_deg=%.3f' % math.degrees(self.x[2]),
                'v=%.4f' % v_body,
                'w=%.4f' % self.x[5],
                'gyro_bias_dps=%.4f' % math.degrees(self.x[6]),
                'Pxy=(%.6f,%.6f)' % (self.P[0,0], self.P[1,1]),
                'Pyaw=%.8f' % self.P[2,2],
                'imu_yaw_deg=%.3f' % math.degrees(wrap(m['yaw_fused'] - self.imu_yaw_session_origin)),
                'imu_yaw_error_deg=%.3f' % math.degrees(wrap(self.x[2] - wrap(m['yaw_fused'] - self.imu_yaw_session_origin))),
            ]

            if self.ref is not None and now - self.ref_stamp_mono < 1.0:
                dx = self.x[0] - self.ref[0]
                dy = self.x[1] - self.ref[1]
                dyaw = wrap(self.x[2] - self.ref[2])
                parts += [
                    'ref_dx=%.4f' % dx,
                    'ref_dy=%.4f' % dy,
                    'ref_dyaw_deg=%.3f' % math.degrees(dyaw),
                ]

            self.status_pub.publish(String(data=' '.join(parts)))


def main(args=None):
    rclpy.init(args=args)
    node = IekfOdomNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
