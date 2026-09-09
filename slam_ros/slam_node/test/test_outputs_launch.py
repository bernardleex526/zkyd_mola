import os
import time
import unittest
from pathlib import Path

import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import lifecycle_msgs.msg
import pytest
import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseWithCovarianceStamped
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import ChangeState, GetState
from nav_msgs.msg import OccupancyGrid, Odometry, Path as PathMessage
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from slam_interfaces.msg import SystemStatus
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import MarkerArray


def _parameters(source_root: Path) -> dict:
    metadata = source_root / "system_tests" / "test_plugins" / "metadata"
    plugins = {
        "source": ("zkyd_mola_test/TestSource", "source.yaml", "local_map_frames"),
        "detector": (
            "zkyd_mola_test/TestDetector",
            "detector.yaml",
            "loop_candidates",
        ),
        "registration": (
            "zkyd_mola_test/TestRegistration",
            "registration.yaml",
            "registration",
        ),
        "backend": ("zkyd_mola_test/TestBackend", "backend.yaml", "pose_graph"),
        "global_map": (
            "zkyd_mola_test/TestGlobalMap",
            "global_map.yaml",
            "global_map",
        ),
        "projection": (
            "zkyd_mola_test/TestProjection",
            "projection.yaml",
            "occupancy",
        ),
    }
    result = {
        "mode": "mapping",
        "max_lateness_ms": 0,
        "optimization_period_ms": 100,
        "plugins.source.params.emit_test_frames": True,
        "plugins.detector.params.marker": 0,
    }
    for role, (class_id, manifest, capability) in plugins.items():
        prefix = f"plugins.{role}"
        result[f"{prefix}.name"] = role
        result[f"{prefix}.type"] = class_id
        result[f"{prefix}.manifest"] = str(metadata / manifest)
        result[f"{prefix}.required_capabilities"] = [capability]
    return result


@pytest.mark.launch_test
def generate_test_description():
    # CTest supplies the same reserved domain to the test and launched nodes.
    source_root = Path(os.environ["ZKYD_MOLA_SOURCE_ROOT"])
    slam_process = launch_ros.actions.LifecycleNode(
        package="slam_node",
        executable="slam_node",
        name="slam_node",
        namespace="",
        output="screen",
        parameters=[_parameters(source_root)],
    )
    return (
        launch.LaunchDescription([slam_process, launch_testing.actions.ReadyToTest()]),
        {"slam_process": slam_process},
    )


class TestCanonicalOutputs(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node("slam_outputs_test")
        cls.change_state = cls.node.create_client(
            ChangeState, "/slam_node/change_state"
        )
        cls.get_state = cls.node.create_client(GetState, "/slam_node/get_state")
        assert cls.change_state.wait_for_service(timeout_sec=15.0)
        assert cls.get_state.wait_for_service(timeout_sec=15.0)

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def _transition(self, transition_id: int, expected_state: int):
        request = ChangeState.Request()
        request.transition.id = transition_id
        future = self.change_state.call_async(request)
        state_query = None
        actual_state = None
        deadline = time.monotonic() + 15.0
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.05)
            if future.done():
                self.assertIsNotNone(future.result())
                self.assertTrue(future.result().success)
                return
            # Reconcile a lost response against the authoritative state, not
            # queued transition events from an earlier lifecycle operation.
            if state_query is None:
                state_query = self.get_state.call_async(GetState.Request())
            elif state_query.done():
                self.assertIsNotNone(state_query.result())
                actual_state = state_query.result().current_state.id
                if actual_state == expected_state:
                    future.cancel()
                    return
                state_query = None
        self.fail(f"transition {transition_id} did not reach {expected_state}; actual state {actual_state}")

    def test_outputs_tf_age_and_single_authority(self):
        transition = lifecycle_msgs.msg.Transition
        self._transition(transition.TRANSITION_CONFIGURE, State.PRIMARY_STATE_INACTIVE)
        self._transition(transition.TRANSITION_ACTIVATE, State.PRIMARY_STATE_ACTIVE)

        transient = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        volatile = QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE)
        received = {}
        subscriptions = [
            self.node.create_subscription(
                PoseWithCovarianceStamped,
                "/slam/pose",
                lambda message: received.__setitem__("pose", message),
                volatile,
            ),
            self.node.create_subscription(
                Odometry,
                "/slam/odometry",
                lambda message: received.__setitem__("odometry", message),
                volatile,
            ),
            self.node.create_subscription(
                PathMessage,
                "/slam/path",
                lambda message: received.__setitem__("path", message),
                transient,
            ),
            self.node.create_subscription(
                PointCloud2,
                "/slam/map_points",
                lambda message: received.__setitem__("points", message),
                transient,
            ),
            self.node.create_subscription(
                OccupancyGrid,
                "/map",
                lambda message: received.__setitem__("map", message),
                transient,
            ),
            self.node.create_subscription(
                MarkerArray,
                "/slam/loop_markers",
                lambda message: received.__setitem__("markers", message),
                transient,
            ),
            self.node.create_subscription(
                DiagnosticArray,
                "/diagnostics",
                lambda message: received.__setitem__("diagnostics", message),
                volatile,
            ),
            self.node.create_subscription(
                SystemStatus,
                "/slam/status",
                lambda message: received.__setitem__("status", message),
                transient,
            ),
            self.node.create_subscription(
                TFMessage,
                "/tf",
                lambda message: received.__setitem__("tf", message),
                QoSProfile(depth=100),
            ),
        ]

        # Fast DDS needs a short discovery window after creating nine reliable
        # endpoints; otherwise the lifecycle response writer can transiently
        # report RMW_RET_TIMEOUT while endpoint matching is still converging.
        time.sleep(1.0)

        required = {
            "pose",
            "odometry",
            "path",
            "points",
            "map",
            "markers",
            "diagnostics",
            "status",
            "tf",
        }
        deadline = time.monotonic() + 10.0
        canonical_tf = None
        tf_age = float("inf")
        while time.monotonic() < deadline and (
            not required.issubset(received) or tf_age >= 0.5
        ):
            rclpy.spin_once(self.node, timeout_sec=0.05)
            for transform in getattr(received.get("tf"), "transforms", []):
                if (
                    transform.header.frame_id == "map"
                    and transform.child_frame_id == "odom"
                ):
                    canonical_tf = transform
                    tf_stamp = rclpy.time.Time.from_msg(canonical_tf.header.stamp)
                    tf_age = (self.node.get_clock().now() - tf_stamp).nanoseconds / 1e9

        self.assertTrue(required.issubset(received), received.keys())
        self.assertIsNotNone(canonical_tf)
        self.assertEqual(received["pose"].header.frame_id, "map")
        self.assertGreater(received["pose"].pose.pose.position.x, 100.0)
        self.assertGreaterEqual(len(received["path"].poses), 1)
        self.assertGreater(received["points"].width, 0)
        self.assertEqual(received["map"].info.width, 1)
        self.assertGreater(received["status"].trajectory_revision, 0)
        self.assertEqual(
            received["status"].trajectory_revision, received["status"].map_revision
        )
        self.assertTrue(received["diagnostics"].status)
        self.assertLess(tf_age, 0.5)
        self.assertEqual(len(self.node.get_publishers_info_by_topic("/tf")), 1)

        self._transition(transition.TRANSITION_DEACTIVATE, State.PRIMARY_STATE_INACTIVE)
        self._transition(
            transition.TRANSITION_CLEANUP, State.PRIMARY_STATE_UNCONFIGURED
        )
        self.assertTrue(subscriptions)


@launch_testing.post_shutdown_test()
class TestProcessExit(unittest.TestCase):
    def test_clean_exit(self, proc_info, slam_process):
        launch_testing.asserts.assertExitCodes(proc_info, process=slam_process)
