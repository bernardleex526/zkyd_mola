from __future__ import annotations

import json
import math
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from lifecycle_msgs.msg import State
from nav_msgs.msg import OccupancyGrid
from rclpy.duration import Duration
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from slam_interfaces.msg import SystemStatus
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from .gate import GateConfig, GateInputs, GateDecision, SafetyGate, TransformWatchdog


def bounded_command(msg: Twist, max_linear: float, max_angular: float,
                    kinematics: str, turning_radius: float) -> Twist | None:
    if not all(math.isfinite(v) for v in (
            msg.linear.x, msg.linear.y, msg.linear.z,
            msg.angular.x, msg.angular.y, msg.angular.z)):
        return None
    result = Twist()
    result.linear.x = msg.linear.x
    result.linear.y = msg.linear.y if kinematics == "omnidirectional" else 0.0
    speed = math.hypot(result.linear.x, result.linear.y)
    if speed > max_linear:
        result.linear.x *= max_linear / speed
        result.linear.y *= max_linear / speed
    yaw_limit = max_angular
    if kinematics == "ackermann":
        yaw_limit = min(yaw_limit, abs(result.linear.x) / turning_radius)
    result.angular.z = max(-yaw_limit, min(msg.angular.z, yaw_limit))
    return result


class SystemSupervisor(Node):
    """Only component allowed to forward Nav2 velocity to the robot."""

    def __init__(self):
        super().__init__("system_supervisor")
        self.declare_parameter("status_timeout_ms", 750)
        self.declare_parameter("localization_timeout_ms", 500)
        self.declare_parameter("tf_timeout_ms", 500)
        self.declare_parameter("stop_republish_ms", 100)
        self.declare_parameter("max_linear_velocity", 0.8)
        self.declare_parameter("max_angular_velocity", 1.2)
        self.declare_parameter("kinematics", "differential")
        self.declare_parameter("minimum_turning_radius", 0.0)
        self._max_linear = float(self.get_parameter("max_linear_velocity").value)
        self._max_angular = float(self.get_parameter("max_angular_velocity").value)
        self._kinematics = str(self.get_parameter("kinematics").value)
        self._turning_radius = float(self.get_parameter("minimum_turning_radius").value)
        if not all(math.isfinite(v) and v > 0 for v in (self._max_linear, self._max_angular)):
            raise ValueError("velocity limits must be finite and positive")
        if self._kinematics == "ackermann" and not (math.isfinite(self._turning_radius) and self._turning_radius > 0):
            raise ValueError("Ackermann requires a positive minimum_turning_radius")
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("input_cmd_topic", "/cmd_vel_nav")
        self.declare_parameter("output_cmd_topic", "/cmd_vel")

        ms = lambda name: int(self.get_parameter(name).value) * 1_000_000
        self._gate = SafetyGate(GateConfig(
            status_timeout_ns=ms("status_timeout_ms"),
            localization_timeout_ns=ms("localization_timeout_ms"),
            tf_timeout_ns=ms("tf_timeout_ms"),
            active_state=State.PRIMARY_STATE_ACTIVE,
            healthy_state=SystemStatus.HEALTH_HEALTHY,
            localization_mode=SystemStatus.MODE_LOCALIZATION,
        ))
        self._map_frame = str(self.get_parameter("map_frame").value).strip("/")
        self._base_frame = str(self.get_parameter("base_frame").value).strip("/")
        if not self._map_frame or not self._base_frame or self._map_frame == self._base_frame:
            raise RuntimeError("map_frame and base_frame must be distinct canonical frames")

        self._status_received_ns = None
        self._pose_received_ns = None
        self._map_received_ns = None
        self._tf_stamp_ns = None
        self._tf_watchdog = TransformWatchdog(ms("tf_timeout_ms"))
        self._lifecycle_state = None
        self._health = None
        self._mode = None
        self._last_reason = "startup"
        self._blocked_since_ns = self._now_ns()
        self._last_stop_latency_ms = 0.0
        self._forwarded_commands = 0
        self._blocked_commands = 0

        self._cmd_pub = self.create_publisher(Twist, str(self.get_parameter("output_cmd_topic").value), 10)
        self._state_pub = self.create_publisher(String, "/system/safety_state", 10)
        self.create_subscription(Twist, str(self.get_parameter("input_cmd_topic").value), self._on_cmd, 10)
        self.create_subscription(SystemStatus, "/slam/status", self._on_status, 10)
        self.create_subscription(PoseWithCovarianceStamped, "/slam/pose", self._on_pose, 10)
        map_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, "/map", self._on_map, map_qos)
        self._tf_buffer = Buffer(cache_time=Duration(seconds=5.0))
        self._tf_listener = TransformListener(self._tf_buffer, self)
        period = max(20, int(self.get_parameter("stop_republish_ms").value)) / 1000.0
        self._steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(period, self._tick, clock=self._steady_clock)

    @staticmethod
    def _now_ns() -> int:
        return time.monotonic_ns()

    def _on_status(self, msg: SystemStatus):
        self._status_received_ns = self._now_ns()
        self._lifecycle_state = int(msg.lifecycle_state)
        self._health = int(msg.health)
        self._mode = int(msg.mode)

    def _on_pose(self, msg: PoseWithCovarianceStamped):
        if msg.header.frame_id.strip("/") == self._map_frame:
            self._pose_received_ns = self._now_ns()

    def _on_map(self, msg: OccupancyGrid):
        valid = (
            msg.header.frame_id.strip("/") == self._map_frame
            and msg.info.width > 0 and msg.info.height > 0
            and math.isfinite(msg.info.resolution) and msg.info.resolution > 0
            and len(msg.data) == msg.info.width * msg.info.height
            and all(-1 <= value <= 100 for value in msg.data)
        )
        self._map_received_ns = self._now_ns() if valid else None

    def _refresh_tf(self):
        try:
            transform = self._tf_buffer.lookup_transform(
                self._map_frame, self._base_frame, rclpy.time.Time())
            stamp = transform.header.stamp
            self._tf_stamp_ns = self._tf_watchdog.observe(
                self.get_clock().now().nanoseconds,
                stamp.sec * 1_000_000_000 + stamp.nanosec, self._now_ns())
        except TransformException:
            self._tf_stamp_ns = None

    def _decision(self):
        now = self._now_ns()
        return now, self._gate.evaluate(GateInputs(
            now_ns=now,
            status_received_ns=self._status_received_ns,
            localization_received_ns=self._pose_received_ns,
            tf_stamp_ns=self._tf_stamp_ns,
            map_received_ns=self._map_received_ns,
            lifecycle_state=self._lifecycle_state,
            health=self._health,
            mode=self._mode,
        ))

    def _zero(self):
        self._cmd_pub.publish(Twist())

    def _on_cmd(self, msg: Twist):
        self._refresh_tf()
        now, decision = self._decision()
        bounded = bounded_command(msg, self._max_linear, self._max_angular,
                                  self._kinematics, self._turning_radius)
        if bounded is None:
            decision = GateDecision(False, "invalid_velocity")
        if decision.motion_allowed:
            self._cmd_pub.publish(bounded)
            self._forwarded_commands += 1
        else:
            self._zero()
            self._blocked_commands += 1
            if self._last_reason == "ready":
                self._blocked_since_ns = now
                self._last_stop_latency_ms = 0.0
        self._last_reason = decision.reason
        self._publish_state(now, decision)

    def _tick(self):
        self._refresh_tf()
        now, decision = self._decision()
        if not decision.motion_allowed:
            self._zero()
            if self._last_reason == "ready":
                self._blocked_since_ns = now
            self._last_stop_latency_ms = max(0.0, (now - self._blocked_since_ns) / 1_000_000.0)
        self._last_reason = decision.reason
        self._publish_state(now, decision)

    def _publish_state(self, now, decision):
        state = String()
        state.data = json.dumps({
            "motion_allowed": decision.motion_allowed,
            "reason": decision.reason,
            "timestamp_monotonic_ns": now,
            "last_stop_latency_ms": self._last_stop_latency_ms,
            "forwarded_commands": self._forwarded_commands,
            "blocked_commands": self._blocked_commands,
        }, sort_keys=True, separators=(",", ":"))
        self._state_pub.publish(state)


def main(args=None):
    rclpy.init(args=args)
    node = SystemSupervisor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
