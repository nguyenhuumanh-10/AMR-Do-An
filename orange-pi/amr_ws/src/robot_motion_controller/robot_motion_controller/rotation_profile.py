"""Single-pass predictive angular braking, pure Python (no ROS dependencies).

IMPORTANT: /cmd_vel_task_raw passes through nav2_velocity_smoother (angular
max_decel=-0.30 rad/s^2, OPEN_LOOP) before the ESP32 wheel loop. Do not
apply another acceleration ramp here. Angular profile calculation belongs
only to Motion Controller; Task Manager sends the requested turn.

Tune DECEL / LATENCY after measuring /iekf/odom and final /cmd_vel on the robot.
These values are engineering starting points, not guarantees of <1% accuracy.
"""
import math

# /robot_nav/config/nav2_params.yaml: velocity_smoother max_decel theta -0.30.
# Lower conservative estimate includes possible servo lag; tune from real data.
EFFECTIVE_BRAKE_DECEL_RADPS2 = 0.25
# ROS timer, IEKF measurement / motor lag after requesting zero velocity.
ESTIMATED_COMMAND_LATENCY_S = 0.14
# Motor calibrated low-speed command; use only BEFORE the brake latch.
MIN_MOVING_RATE_RADPS = 0.055
# At final degrees constrain actual speed so that stop prediction is reliable.
FINE_ZONE_RAD = math.radians(30.0)


class OnePassRotation:
    """One-direction speed planning. Brake latch cannot undo a turn.

    Remaining angle and measured angular rate are signed in ROS yaw sense.
    Caller supplies a FIXED initial sign. The sign never follows the error
    when the angle crosses zero. Once braking, only zero is returned.
    """

    def __init__(self, direction, max_rate_radps, tolerance_rad):
        if direction not in (-1, 1):
            raise ValueError('direction must be -1 or +1')
        if not (math.isfinite(max_rate_radps) and max_rate_radps > 0.0):
            raise ValueError('invalid max angular speed')
        if not (math.isfinite(tolerance_rad) and tolerance_rad > 0.0):
            raise ValueError('invalid angular tolerance')
        self.direction = direction
        self.max_rate = max_rate_radps
        self.tolerance = tolerance_rad
        self.braking = False
        self.stop_distance = 0.0

    def command(self, signed_remaining_rad, signed_measured_rate_radps):
        remaining = self.direction * float(signed_remaining_rad)
        speed_toward = max(0.0, self.direction * float(signed_measured_rate_radps))
        if not (math.isfinite(remaining) and math.isfinite(speed_toward)):
            self.braking = True
            return 0.0
        if self.braking:
            return 0.0

        # Small reserve for TF quantization and loop/sample skew. This is not
        # an acceptance threshold; the final pose is still measured and checked.
        reserve = min(math.radians(0.10), 0.20 * self.tolerance)
        decel = EFFECTIVE_BRAKE_DECEL_RADPS2
        self.stop_distance = (speed_toward * ESTIMATED_COMMAND_LATENCY_S
                              + speed_toward * speed_toward / (2.0 * decel)
                              + reserve)
        if remaining <= self.stop_distance:
            self.braking = True
            return 0.0

        # Velocity envelope: reach the final degrees slowly even when the
        # long sweep was fast. Real Nav2 smoother performs the acceleration
        # and deceleration ramp downstream; avoid two competing rampers.
        local_max = min(self.max_rate,
                        MIN_MOVING_RATE_RADPS + (self.max_rate - MIN_MOVING_RATE_RADPS)
                        * min(1.0, remaining / FINE_ZONE_RAD))
        permitted = math.sqrt(2.0 * decel * max(
            0.0, remaining - speed_toward * ESTIMATED_COMMAND_LATENCY_S - reserve))
        target = min(self.max_rate, local_max, permitted,
                     max(MIN_MOVING_RATE_RADPS, 1.65 * remaining))
        return self.direction * max(0.0, target)
