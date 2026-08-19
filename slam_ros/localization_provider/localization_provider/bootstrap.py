import math
import sys

import rclpy
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState
from rclpy.node import Node
from slam_interfaces.srv import LoadMap, SetInitialPose


class LocalizationBootstrap(Node):
    """Atomically prepares slam_node localization before activation."""

    def __init__(self):
        super().__init__("localization_bootstrap")
        self.archive = str(self.declare_parameter("map_archive", "").value)
        self.map_frame = str(self.declare_parameter("map_frame", "map").value)
        self.x = float(self.declare_parameter("initial_x", 0.0).value)
        self.y = float(self.declare_parameter("initial_y", 0.0).value)
        self.yaw = float(self.declare_parameter("initial_yaw", 0.0).value)
        self.xy_variance = float(self.declare_parameter("initial_xy_variance", 0.25).value)
        self.yaw_variance = float(self.declare_parameter("initial_yaw_variance", 0.0685).value)
        if not self.archive:
            raise RuntimeError("map_archive is required")
        values = (self.x, self.y, self.yaw, self.xy_variance, self.yaw_variance)
        if not all(math.isfinite(value) for value in values):
            raise RuntimeError("initial pose values must be finite")
        if self.xy_variance < 0.0 or self.yaw_variance < 0.0:
            raise RuntimeError("initial pose variances must be non-negative")

    def _call(self, client, request, label):
        if not client.wait_for_service(timeout_sec=10.0):
            raise RuntimeError(f"{label} service is unavailable")
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=30.0)
        if not future.done() or future.result() is None:
            raise RuntimeError(f"{label} service timed out")
        return future.result()

    def run(self):
        load_client = self.create_client(LoadMap, "/slam/load_map")
        load_request = LoadMap.Request()
        load_request.absolute_path = self.archive
        loaded = self._call(load_client, load_request, "load_map")
        if not loaded.success:
            raise RuntimeError(f"load_map rejected: {loaded.message}")

        pose_client = self.create_client(SetInitialPose, "/slam/set_initial_pose")
        pose_request = SetInitialPose.Request()
        pose_request.initial_pose.header.stamp = self.get_clock().now().to_msg()
        pose_request.initial_pose.header.frame_id = self.map_frame
        pose_request.initial_pose.pose.pose.position.x = self.x
        pose_request.initial_pose.pose.pose.position.y = self.y
        pose_request.initial_pose.pose.pose.orientation.z = math.sin(self.yaw / 2.0)
        pose_request.initial_pose.pose.pose.orientation.w = math.cos(self.yaw / 2.0)
        pose_request.initial_pose.pose.covariance[0] = self.xy_variance
        pose_request.initial_pose.pose.covariance[7] = self.xy_variance
        pose_request.initial_pose.pose.covariance[35] = self.yaw_variance
        seeded = self._call(pose_client, pose_request, "set_initial_pose")
        if not seeded.success:
            raise RuntimeError(f"set_initial_pose rejected: {seeded.message}")

        state_client = self.create_client(ChangeState, "/slam_node/change_state")
        state_request = ChangeState.Request()
        state_request.transition.id = Transition.TRANSITION_ACTIVATE
        activated = self._call(state_client, state_request, "activate slam_node")
        if not activated.success:
            raise RuntimeError("slam_node activation was rejected")
        self.get_logger().info("localization map and initial pose accepted; slam_node active")


def main(args=None):
    rclpy.init(args=args)
    node = None
    exit_code = 0
    try:
        node = LocalizationBootstrap()
        node.run()
    except Exception as exception:
        exit_code = 2
        if node is not None:
            node.get_logger().error(str(exception))
        else:
            print(f"localization bootstrap: {exception}", file=sys.stderr)
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    raise SystemExit(exit_code)
