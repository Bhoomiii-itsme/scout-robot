"""operator_drive: "forward" / "back" until "stop"; "left" / "right" turn on the spot by turn_deg (90) and stop.

Subscribes: /operator/drive (String: forward | back | left | right | stop), /motion/release (Bool).
Publishes:  Twist on output_topic (default /cmd_vel_operator, an input of the motion gate) at rate_hz while a
            direction is active, and /operator/drive_state (String, latched).

Everything downstream still applies: cmd_vel_gate (release, safety stop, speed cap) and base_controller.
The drive stops by itself when the release drops (STOP, "not yet", lost radio link) or the node is told
"stop". Slow speeds on purpose; a new direction replaces the old one.
"""
from __future__ import annotations

import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class OperatorDrive(Node):
    def __init__(self) -> None:
        super().__init__("operator_drive")
        p = self.declare_parameter
        p("output_topic", "/cmd_vel_operator")   # cmd_vel_gate extra input (needs no Nav2 goal)
        p("linear_speed", 0.12)      # m/s (firmware stalls below ~0.09 m/s per wheel)
        p("angular_speed", 0.7)      # rad/s (in-place turn: ~0.11 m/s per wheel)
        p("rate_hz", 10.0)
        p("turn_deg", 90.0)          # left / right turn this far, then stop
        p("turn_lead_deg", 8.0)      # stop this much early (the robot coasts a little)
        p("odom_topic", "/odometry/filtered")
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.v, self.w = float(g("linear_speed")), float(g("angular_speed"))
        self.dir = "stop"
        self.yaw = None
        self.yaw_t = 0.0
        self.turned = 0.0
        self.last_yaw = None
        self.turn_t0 = 0.0
        self.turn_goal = math.radians(float(g("turn_deg")) - float(g("turn_lead_deg")))
        self.create_subscription(Odometry, str(g("odom_topic")), self.on_odom, 10)
        self.pub = self.create_publisher(Twist, str(g("output_topic")), 10)
        self.state_pub = self.create_publisher(String, "/operator/drive_state", LATCHED)
        self.create_subscription(String, "/operator/drive", self.on_drive, 10)
        self.create_subscription(Bool, "/motion/release", self.on_release, 10)
        self.create_timer(1.0 / float(g("rate_hz")), self.tick)
        self.set_dir("stop", "start-up")

    def set_dir(self, d: str, why: str) -> None:
        if d != self.dir or why == "start-up":
            self.get_logger().info(f"drive: {d} ({why})")
        was, self.dir = self.dir, d
        self.state_pub.publish(String(data=d))
        if d == "stop" and was != "stop":
            for _ in range(3):
                self.pub.publish(Twist())   # one clean zero for the gate

    def on_odom(self, m: Odometry) -> None:
        q = m.pose.pose.orientation
        self.yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.yaw_t = time.monotonic()

    def on_drive(self, m: String) -> None:
        d = (m.data or "").strip().lower()
        if d in ("forward", "back", "left", "right", "stop"):
            if d in ("left", "right"):
                self.turned, self.last_yaw, self.turn_t0 = 0.0, self.yaw, time.monotonic()
            self.set_dir(d, "operator")

    def on_release(self, m: Bool) -> None:
        if not m.data and self.dir != "stop":
            self.set_dir("stop", "motors locked")

    def tick(self) -> None:
        if self.dir == "stop":
            return
        if self.dir in ("left", "right"):
            if self.yaw is not None and self.last_yaw is not None:
                dy = math.atan2(math.sin(self.yaw - self.last_yaw), math.cos(self.yaw - self.last_yaw))
                self.turned += abs(dy)
            self.last_yaw = self.yaw
            # odometry missing or frozen (e.g. wheel odom silent): time-based fallback. Never longer than
            # 2x the nominal turn time, so a stuck wheel or odometry can not make it spin round and round.
            nominal = self.turn_goal / max(self.w, 0.1)
            now = time.monotonic()
            el = now - self.turn_t0
            no_odom = self.yaw is None or now - self.yaw_t > 0.5
            stuck = el >= nominal and self.turned < 0.5 * self.turn_goal      # odometry not following the turn
            if self.turned >= self.turn_goal or ((no_odom or stuck) and el >= nominal) or el >= 2 * nominal:
                self.set_dir("stop", f"turned {math.degrees(self.turned):.0f} deg")
                return
        t = Twist()
        if self.dir == "forward":
            t.linear.x = self.v
        elif self.dir == "back":
            t.linear.x = -self.v
        elif self.dir == "left":
            t.angular.z = self.w
        elif self.dir == "right":
            t.angular.z = -self.w
        self.pub.publish(t)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = OperatorDrive()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
