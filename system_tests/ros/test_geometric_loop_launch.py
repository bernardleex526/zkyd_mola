import math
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
from lifecycle_msgs.srv import ChangeState
from nav_msgs.msg import Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py import point_cloud2
from slam_interfaces.msg import SystemStatus
from std_msgs.msg import Header
from visualization_msgs.msg import MarkerArray


def _plugin(source_root: Path, package: str, class_id: str, capability: str):
    prefix = f"plugins.{package}"
    return {
        f"{prefix}.name": package,
        f"{prefix}.type": class_id,
        f"{prefix}.manifest": str(
            source_root / "slam_plugins" / package / "plugin_description.yaml"
        ),
        f"{prefix}.required_capabilities": [capability],
    }


def _parameters(source_root: Path) -> dict:
    parameters = {
        "mode": "mapping",
        "max_lateness_ms": 0,
        "optimization_period_ms": 100,
        "loop_max_fitness": 0.35,
        "loop_min_overlap": 0.30,
        "loop_max_translation_deviation_m": 3.0,
        "loop_max_rotation_deviation_rad": 0.75,
        "plugins.source.name": "source",
        "plugins.source.type": "zkyd_mola/FastLio2Adapter",
        "plugins.source.manifest": str(
            source_root / "slam_ros" / "fastlio2_adapter" / "plugin_description.yaml"
        ),
        "plugins.source.required_capabilities": ["local_map_frames"],
        "plugins.source.params.odometry_topic": "/geometric_loop/odometry",
        "plugins.source.params.local_cloud_topic": "/geometric_loop/cloud",
        "plugins.source.params.input_odom_frame": "camera_init",
        "plugins.source.params.input_base_frame": "body",
        "plugins.source.params.input_cloud_frame": "body",
        "plugins.source.params.odom_frame": "odom",
        "plugins.source.params.base_frame": "base_link",
        "plugins.source.params.cloud_frame": "base_link",
        "plugins.source.params.sync_window_ms": 20,
        "plugins.source.params.message_timeout_ms": 500,
        "plugins.source.params.queue_capacity": 100,
        "plugins.source.params.keyframe_distance_m": 0.05,
        "plugins.source.params.keyframe_rotation_rad": 0.05,
        "plugins.source.params.keyframe_max_interval_ms": 50,
        "plugins.source.params.t_base_cloud": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
    }
    for role, package, class_id, capability in (
        (
            "detector",
            "detector_scancontext",
            "zkyd_mola/ScanContextDetector",
            "loop_candidates",
        ),
        (
            "registration",
            "registration_open3d",
            "zkyd_mola/Open3dGicpRegistration",
            "registration",
        ),
        ("backend", "backend_gtsam", "zkyd_mola/GtsamBackend", "pose_graph"),
        ("global_map", "map_voxel", "zkyd_mola/VoxelGlobalMap", "global_map"),
        (
            "projection",
            "projection_occupancy",
            "zkyd_mola/HeightFilteredProjection",
            "occupancy",
        ),
    ):
        plugin = _plugin(source_root, package, class_id, capability)
        for key, value in plugin.items():
            parameters[key.replace(f"plugins.{package}", f"plugins.{role}")] = value
    parameters.update(
        {
            "plugins.detector.params.min_keyframe_gap": 10,
            "plugins.detector.params.score_threshold": 0.60,
            "plugins.registration.params.max_correspondence_distance_m": 0.75,
            "plugins.registration.params.min_overlap": 0.30,
            "plugins.registration.params.max_fitness": 0.35,
            "plugins.registration.params.max_iterations": 100,
            "plugins.global_map.params.voxel_leaf_size_m": 0.10,
            "plugins.projection.params.resolution_m": 0.10,
            "plugins.projection.params.min_height_m": -1.0,
            "plugins.projection.params.max_height_m": 3.0,
        }
    )
    return parameters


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


def _world_cloud(radial_offset: float = 0.0):
    points = []
    for ring in range(5):
        radius = 2.0 + ring * 4.0 + radial_offset
        for sector in range(24):
            angle = 2.0 * math.pi * sector / 24.0
            height = 0.3 + 0.2 * ring + 0.015 * sector
            points.append(
                (
                    radius * math.cos(angle),
                    radius * math.sin(angle),
                    height,
                    float(ring * 24 + sector),
                )
            )
    return points


def _to_local(points, x: float, y: float, yaw: float):
    cosine = math.cos(yaw)
    sine = math.sin(yaw)
    return [
        (
            cosine * (px - x) + sine * (py - y),
            -sine * (px - x) + cosine * (py - y),
            pz,
            intensity,
        )
        for px, py, pz, intensity in points
    ]


class TestGeometricLoop(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node("geometric_loop_test")
        cls.change_state = cls.node.create_client(
            ChangeState, "/slam_node/change_state"
        )
        cls.odometry = cls.node.create_publisher(
            Odometry, "/geometric_loop/odometry", 20
        )
        cls.cloud = cls.node.create_publisher(PointCloud2, "/geometric_loop/cloud", 20)
        transient = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        cls.status = None
        cls.markers = None
        cls.status_subscription = cls.node.create_subscription(
            SystemStatus,
            "/slam/status",
            lambda message: setattr(cls, "status", message),
            transient,
        )
        cls.marker_subscription = cls.node.create_subscription(
            MarkerArray,
            "/slam/loop_markers",
            lambda message: setattr(cls, "markers", message),
            transient,
        )
        assert cls.change_state.wait_for_service(timeout_sec=15.0)

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def _wait(self, predicate, timeout=20.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.05)
            if predicate():
                return True
        return False

    def _transition(self, transition_id: int):
        request = ChangeState.Request()
        request.transition.id = transition_id
        future = self.change_state.call_async(request)
        self.assertTrue(self._wait(lambda: future.done(), 20.0))
        self.assertIsNotNone(future.result())
        self.assertTrue(future.result().success)

    def _publish(self, odom_pose, local_points):
        self.assertTrue(
            self._wait(
                lambda: self.odometry.get_subscription_count() > 0
                and self.cloud.get_subscription_count() > 0
            )
        )
        stamp = self.node.get_clock().now().to_msg()
        x, y, yaw = odom_pose
        odometry = Odometry()
        odometry.header = Header(stamp=stamp, frame_id="camera_init")
        odometry.child_frame_id = "body"
        odometry.pose.pose.position.x = x
        odometry.pose.pose.position.y = y
        odometry.pose.pose.orientation.z = math.sin(yaw / 2.0)
        odometry.pose.pose.orientation.w = math.cos(yaw / 2.0)
        fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(
                name="intensity", offset=12, datatype=PointField.FLOAT32, count=1
            ),
        ]
        cloud = point_cloud2.create_cloud(
            Header(stamp=stamp, frame_id="body"), fields, local_points
        )
        self.odometry.publish(odometry)
        self.cloud.publish(cloud)
        for _ in range(3):
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def test_accepts_geometric_loop_and_rejects_descriptor_only_match(self):
        transition = lifecycle_msgs.msg.Transition
        self._transition(transition.TRANSITION_CONFIGURE)
        self._transition(transition.TRANSITION_ACTIVATE)

        world = _world_cloud()
        path = [
            (0.0, 0.0, 0.0),
            (1.0, 0.0, 0.0),
            (2.0, 0.0, 0.0),
            (3.0, 0.0, 0.0),
            (3.0, 1.0, 0.0),
            (3.0, 2.0, 0.0),
            (3.0, 3.0, 0.0),
            (2.0, 3.0, 0.0),
            (1.0, 3.0, 0.0),
            (0.0, 3.0, 0.0),
            (0.0, 2.0, 0.0),
            (0.0, 1.0, 0.0),
            (0.4, 0.1, 0.12),
        ]
        for true_pose in path[:-1]:
            self._publish(true_pose, _to_local(world, *true_pose))
        true_loop_pose = path[-1]
        odometry_loop_pose = (0.6, 0.0, 0.18)
        self._publish(odometry_loop_pose, _to_local(world, *true_loop_pose))

        self.assertTrue(
            self._wait(
                lambda: self.status is not None
                and self.status.loop_candidates >= 1
                and self.status.loop_constraints >= 1
                and self.markers is not None
                and len(self.markers.markers) >= 1,
                30.0,
            ),
            str(self.status) if self.status is not None else "no status",
        )
        accepted_loops = self.status.loop_constraints
        marker = self.markers.markers[0]
        self.assertEqual(marker.header.frame_id, "map")
        self.assertEqual(len(marker.points), 2)
        separation = math.hypot(
            marker.points[1].x - marker.points[0].x,
            marker.points[1].y - marker.points[0].y,
        )
        self.assertGreater(separation, 0.05)

        bad_cloud = _world_cloud(radial_offset=1.5)
        self._publish((0.9, 0.0, 0.18), bad_cloud)
        self.assertTrue(
            self._wait(
                lambda: self.status is not None
                and self.status.loop_registration_rejected >= 1,
                20.0,
            )
        )
        self.assertEqual(self.status.loop_constraints, accepted_loops)

        self._transition(transition.TRANSITION_DEACTIVATE)
        self._transition(transition.TRANSITION_CLEANUP)


@launch_testing.post_shutdown_test()
class TestProcessExit(unittest.TestCase):
    def test_clean_exit(self, proc_info, slam_process):
        launch_testing.asserts.assertExitCodes(proc_info, process=slam_process)
