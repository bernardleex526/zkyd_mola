import json
import os
import shutil
import tempfile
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
from lifecycle_msgs.msg import State, TransitionEvent
from lifecycle_msgs.srv import ChangeState, GetState
from nav_msgs.msg import OccupancyGrid, Path as PathMessage
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from slam_interfaces.srv import LoadMap, ResetSession, SaveMap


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
        "mode": "localization",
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
    os.environ["ROS_DOMAIN_ID"] = str(200 + (os.getpid() % 20))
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


class TestMapServices(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node("slam_map_services_test")
        cls.observed_state = None
        cls.transition_events = cls.node.create_subscription(
            TransitionEvent,
            "/slam_node/transition_event",
            lambda message: setattr(cls, "observed_state", message.goal_state.id),
            10,
        )
        cls.change_state = cls.node.create_client(
            ChangeState, "/slam_node/change_state"
        )
        cls.get_state = cls.node.create_client(GetState, "/slam_node/get_state")
        cls.save_map = cls.node.create_client(SaveMap, "/slam/save_map")
        cls.load_map = cls.node.create_client(LoadMap, "/slam/load_map")
        cls.reset_session = cls.node.create_client(ResetSession, "/slam/reset_session")
        for client in (
            cls.change_state,
            cls.get_state,
            cls.save_map,
            cls.load_map,
            cls.reset_session,
        ):
            assert client.wait_for_service(timeout_sec=15.0)

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def _transition(self, transition_id: int, expected_state: int):
        type(self).observed_state = None
        request = ChangeState.Request()
        request.transition.id = transition_id
        future = self.change_state.call_async(request)
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.05)
            if future.done():
                self.assertIsNotNone(future.result())
                self.assertTrue(future.result().success)
                return
            if self.observed_state == expected_state:
                future.cancel()
                return
        future.cancel()
        state = self._call(self.get_state, GetState.Request())
        self.assertEqual(state.current_state.id, expected_state)

    def _call(self, client, request):
        for _ in range(3):
            future = client.call_async(request)
            rclpy.spin_until_future_complete(self.node, future, timeout_sec=5.0)
            if future.done() and future.result() is not None:
                return future.result()
            future.cancel()
        self.fail(f"service {client.srv_name} did not return a response")

    def test_atomic_save_load_and_reset_contract(self):
        transition = lifecycle_msgs.msg.Transition
        with tempfile.TemporaryDirectory(prefix="zkyd-mola-services-") as temporary:
            archive = Path(temporary) / "archive"
            self._transition(
                transition.TRANSITION_CONFIGURE, State.PRIMARY_STATE_INACTIVE
            )
            self._transition(transition.TRANSITION_ACTIVATE, State.PRIMARY_STATE_ACTIVE)

            deadline = time.monotonic() + 10.0
            save_response = None
            while time.monotonic() < deadline:
                request = SaveMap.Request()
                request.absolute_path = str(archive)
                save_response = self._call(self.save_map, request)
                if save_response.success:
                    break
                time.sleep(0.1)
            self.assertIsNotNone(save_response)
            self.assertTrue(save_response.success, save_response.message)
            for filename in (
                "map.pcd",
                "map.pgm",
                "map.yaml",
                "trajectory.csv",
                "session.json",
            ):
                self.assertGreater((archive / filename).stat().st_size, 0)

            load_request = LoadMap.Request()
            load_request.absolute_path = str(archive)
            active_load = self._call(self.load_map, load_request)
            self.assertFalse(active_load.success)
            self.assertIn("inactive", active_load.message.lower())

            active_reset_request = ResetSession.Request()
            active_reset_request.preserve_loaded_map = False
            active_reset = self._call(self.reset_session, active_reset_request)
            self.assertFalse(active_reset.success)
            self.assertIn("inactive", active_reset.message.lower())

            unwritable_request = SaveMap.Request()
            unwritable_request.absolute_path = "/proc/zkyd-mola-service/archive"
            unwritable = self._call(self.save_map, unwritable_request)
            self.assertFalse(unwritable.success)

            self._transition(
                transition.TRANSITION_DEACTIVATE, State.PRIMARY_STATE_INACTIVE
            )

            original_pcd = (archive / "map.pcd").read_bytes()
            (archive / "map.pcd").write_bytes(original_pcd + b"corrupt\n")
            corrupt = self._call(self.load_map, load_request)
            self.assertFalse(corrupt.success)
            self.assertIn("sha256", corrupt.message.lower())

            restore_request = SaveMap.Request()
            restore_request.absolute_path = str(archive)
            restored = self._call(self.save_map, restore_request)
            self.assertTrue(restored.success, restored.message)
            good_archive = Path(temporary) / "good-archive"
            shutil.copytree(archive, good_archive)

            session_path = archive / "session.json"
            session = json.loads(session_path.read_text(encoding="utf-8"))
            session["format_version"] = 99
            session_path.write_text(json.dumps(session), encoding="utf-8")
            bad_version = self._call(self.load_map, load_request)
            self.assertFalse(bad_version.success)
            self.assertIn("format_version", bad_version.message)

            load_request.absolute_path = str(good_archive)
            loaded = self._call(self.load_map, load_request)
            self.assertTrue(loaded.success, loaded.message)

            preserve = ResetSession.Request()
            preserve.preserve_loaded_map = True
            preserved = self._call(self.reset_session, preserve)
            self.assertTrue(preserved.success, preserved.message)

            transient = QoSProfile(
                depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            )
            received = {}
            activation_ns = self.node.get_clock().now().nanoseconds

            def record_fresh(name, message):
                stamp_ns = (
                    message.header.stamp.sec * 1_000_000_000
                    + message.header.stamp.nanosec
                )
                if stamp_ns >= activation_ns:
                    received[name] = message

            subscriptions = [
                self.node.create_subscription(
                    PathMessage,
                    "/slam/path",
                    lambda message: record_fresh("path", message),
                    transient,
                ),
                self.node.create_subscription(
                    PointCloud2,
                    "/slam/map_points",
                    lambda message: record_fresh("points", message),
                    transient,
                ),
                self.node.create_subscription(
                    OccupancyGrid,
                    "/map",
                    lambda message: record_fresh("map", message),
                    transient,
                ),
            ]
            self._transition(transition.TRANSITION_ACTIVATE, State.PRIMARY_STATE_ACTIVE)
            deadline = time.monotonic() + 5.0
            while time.monotonic() < deadline and len(received) != 3:
                rclpy.spin_once(self.node, timeout_sec=0.05)
            self.assertEqual(set(received), {"path", "points", "map"})
            self.assertGreater(len(received["path"].poses), 0)
            self.assertGreater(received["points"].width, 0)
            self.assertGreater(received["map"].info.width, 0)
            self._transition(
                transition.TRANSITION_DEACTIVATE, State.PRIMARY_STATE_INACTIVE
            )

            clear = ResetSession.Request()
            clear.preserve_loaded_map = False
            cleared = self._call(self.reset_session, clear)
            self.assertTrue(cleared.success, cleared.message)
            empty_save = self._call(self.save_map, restore_request)
            self.assertFalse(empty_save.success)
            self.assertIn("map", empty_save.message.lower())
            self.assertTrue(subscriptions)

            self._transition(
                transition.TRANSITION_CLEANUP, State.PRIMARY_STATE_UNCONFIGURED
            )


@launch_testing.post_shutdown_test()
class TestProcessExit(unittest.TestCase):
    def test_clean_exit(self, proc_info, slam_process):
        launch_testing.asserts.assertExitCodes(proc_info, process=slam_process)
