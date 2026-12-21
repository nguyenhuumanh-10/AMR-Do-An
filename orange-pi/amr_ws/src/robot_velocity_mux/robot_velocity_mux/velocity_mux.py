
#!/usr/bin/env python3

import json
import math
import time

import rclpy

from rclpy.node import Node
from geometry_msgs.msg import Twist, TwistStamped
from std_msgs.msg import String


class VelocityMux(Node):

    def __init__(self):
        super().__init__("robot_task_velocity_mux")

        self.declare_parameter(
            "stamped_cmd_vel", False
        )

        self.declare_parameter(
            "nav_topic", "/cmd_vel_nav_raw"
        )

        self.declare_parameter(
            "dock_topic", "/robot_task/dock_cmd"
        )

        self.declare_parameter(
            "nav2_dock_topic", "/robot_task/dock_nav2_cmd"
        )

        self.declare_parameter(
            "output_topic", "/cmd_vel_task_raw"
        )

        self.declare_parameter(
            "mode_timeout_s", 0.35
        )

        self.declare_parameter(
            "command_timeout_s", 0.25
        )

        self.stamped = bool(
            self.get_parameter(
                "stamped_cmd_vel"
            ).value
        )

        msg_type = (
            TwistStamped
            if self.stamped
            else Twist
        )

        self.mode_timeout = float(
            self.get_parameter(
                "mode_timeout_s"
            ).value
        )

        self.command_timeout = float(
            self.get_parameter(
                "command_timeout_s"
            ).value
        )

        if not 0.1 <= self.mode_timeout <= 2.0:
            raise ValueError("INVALID_MODE_TIMEOUT")

        if not 0.1 <= self.command_timeout <= 2.0:
            raise ValueError("INVALID_COMMAND_TIMEOUT")

        self.mode = "STOP"
        self.mode_at = 0.0

        self.nav_msg = None
        self.nav_at = 0.0

        self.dock_msg = None
        self.dock_at = 0.0

        self.nav2_dock_msg = None
        self.nav2_dock_at = 0.0

        self.diag_at = 0.0

        self.out_pub = self.create_publisher(
            msg_type,
            str(
                self.get_parameter(
                    "output_topic"
                ).value
            ),
            10
        )

        self.diag_pub = self.create_publisher(
            String,
            "/robot_task/velocity_mux_status",
            10
        )

        self.create_subscription(
            msg_type,
            str(
                self.get_parameter(
                    "nav_topic"
                ).value
            ),
            self.on_nav,
            10
        )

        self.create_subscription(
            msg_type,
            str(
                self.get_parameter(
                    "dock_topic"
                ).value
            ),
            self.on_dock,
            10
        )

        self.create_subscription(
            msg_type,
            str(self.get_parameter("nav2_dock_topic").value),
            self.on_nav2_dock,
            10
        )

        self.create_subscription(
            String,
            "/robot_task/motion_mode",
            self.on_mode,
            10
        )

        self.create_timer(0.05, self.tick)

    def on_mode(self, msg):
        if msg.data not in ("STOP", "NAV", "DOCK", "DOCK_NAV2"):
            return

        if msg.data != self.mode:
            self.nav_msg = None
            self.dock_msg = None
            self.nav2_dock_msg = None
            self.nav_at = 0.0
            self.dock_at = 0.0
            self.nav2_dock_at = 0.0

        self.mode = msg.data
        self.mode_at = time.monotonic()

    def on_nav(self, msg):
        self.nav_msg = msg
        self.nav_at = time.monotonic()

    def on_dock(self, msg):
        self.dock_msg = msg
        self.dock_at = time.monotonic()

    def on_nav2_dock(self, msg):
        self.nav2_dock_msg = msg
        self.nav2_dock_at = time.monotonic()

    @staticmethod
    def planar(msg):
        twist = (
            msg.twist
            if isinstance(msg, TwistStamped)
            else msg
        )

        values = (
            twist.linear.x,
            twist.linear.y,
            twist.linear.z,
            twist.angular.x,
            twist.angular.y,
            twist.angular.z
        )

        if not all(
            math.isfinite(float(v))
            for v in values
        ):
            return None

        if any(
            abs(float(v)) > 1e-4
            for v in (
                twist.linear.y,
                twist.linear.z,
                twist.angular.x,
                twist.angular.y
            )
        ):
            return None

        return (
            float(twist.linear.x),
            float(twist.angular.z)
        )

    def tick(self):
        now = time.monotonic()

        mode_fresh = (
            now - self.mode_at <
            self.mode_timeout
        )

        mode = (
            self.mode
            if mode_fresh
            else "STOP"
        )

        src = None
        source = "NONE"
        age = None

        if mode == "NAV":
            age = now - self.nav_at

            if (
                self.nav_msg is not None
                and age <= self.command_timeout
            ):
                src = self.nav_msg
                source = "NAV"

        elif mode == "DOCK":
            age = now - self.dock_at

            if (
                self.dock_msg is not None
                and age <= self.command_timeout
            ):
                src = self.dock_msg
                source = "DOCK"

        elif mode == "DOCK_NAV2":
            age = now - self.nav2_dock_at
            if (self.nav2_dock_msg is not None and
                    age <= self.command_timeout):
                src = self.nav2_dock_msg
                source = "DOCK_NAV2"

        values = (
            self.planar(src)
            if src is not None
            else None
        )

        if values is None:
            v = 0.0
            w = 0.0

            if src is not None:
                source = "INVALID_CMD"

            elif mode != "STOP":
                source = "CMD_STALE"

        else:
            v, w = values

        if self.stamped:
            out = TwistStamped()

            out.header.stamp = (
                self.get_clock()
                .now()
                .to_msg()
            )

            out.header.frame_id = "base_link"
            out.twist.linear.x = v
            out.twist.angular.z = w

        else:
            out = Twist()
            out.linear.x = v
            out.angular.z = w

        self.out_pub.publish(out)

        if now - self.diag_at >= 1.0:
            self.diag_at = now

            report = {
                "requested_mode": self.mode,
                "effective_mode": mode,
                "source": source,
                "mode_age_s": round(
                    now - self.mode_at, 3
                ),
                "cmd_age_s": (
                    None if age is None
                    else round(age, 3)
                ),
                "linear_x": round(v, 5),
                "angular_z": round(w, 5)
            }

            self.diag_pub.publish(
                String(
                    data=json.dumps(report)
                )
            )


def main(args=None):
    rclpy.init(args=args)

    node = VelocityMux()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        stop = (
            TwistStamped()
            if node.stamped
            else Twist()
        )

        node.out_pub.publish(stop)
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
