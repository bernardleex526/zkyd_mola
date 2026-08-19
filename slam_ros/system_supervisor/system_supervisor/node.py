from __future__ import annotations

import json
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from lifecycle_msgs.msg import State
from nav_msgs.msg import OccupancyGrid
from rclpy.duration import Duration
from rclpy.node import Node
from slam_interfaces.msg import SystemStatus
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from .gate import GateConfig, GateInputs, SafetyGate


class SystemSupervisor(Node):
    """Only component allowed to forward Nav2 velocity to the robot."""

    def __init__(self):
        super().__init__("system_supervisor")
        self.declare_parameter("status_timeout_ms", 750)
        self.declare_parameter("localization_timeout_ms", 500)
        self.declare_parameter("tf_timeout_ms", 500)
        self.declare_parameter("map_timeout_ms", 5000)
        self.declare_parameter("stop_republish_ms", 100)
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("input_cmd_topic", "/cmd_vel_nav")
        self.declare_parameter("output_cmd_topic", "/cmd_vel")

        ms = lambda name: int(self.get_parameter(name).value) * 1_000_000
        self._gate = SafetyGate(GateConfig(
            status_timeout_ns=ms("status_timeout_ms"),
            localization_timeout_ns=ms("localization_timeout_ms"),
            tf_timeout_ns=ms("tf_timeout_ms"),
            map_timeout_ns=ms("map_timeout_ms"),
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
        self.create_subscription(OccupancyGrid, "/map", self._on_map, 1)
        self._tf_buffer = Buffer(cache_time=Duration(seconds=5.0))
        self._tf_listener = TransformListener(self._tf_buffer, self)
        period = max(20, int(self.get_parameter("stop_republish_ms").value)) / 1000.0
        self.create_timer(period, self._tick)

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
        if msg.header.frame_id.strip("/") == self._map_frame and msg.info.width > 0 and msg.info.height > 0:
            self._map_received_ns = self._now_ns()

    def _refresh_tf(self):
        try:
            transform = self._tf_buffer.lookup_transform(self._map_frame, self._base_frame, rclpy.time.Time())
            # Receipt age is used with steady time; the transform's ROS stamp is
            # not comparable when use_sim_time is enabled.
            if transform.header.frame_id.strip("/") == self._map_frame:
                self._tf_stamp_ns = self._now_ns()
        except TransformException:
            pass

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
        if decision.motion_allowed:
            self._cmd_pub.publish(msg)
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
