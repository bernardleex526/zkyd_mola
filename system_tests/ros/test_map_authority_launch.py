"""Launch-level /map single-publisher authority test for the parameterized map frame.

Independent processes (fastlio2_provider + slam_node with
RemoteProviderSource) on an explicit ROS_DOMAIN_ID. The slam_node is
configured with a non-default map frame (frames.map = "map_custom" and
plugins.global_map.params.map_frame = "map_custom") to exercise, end to end,
the map_voxel frame-name parameterization that flows into the /map OccupancyGrid
header and the canonical map -> odom TF parent frame.

Asserts:
  - activation mirrors production ordering (provider first, then slam);
  - a continuous odometry+cloud stream (fixed cadence, publish/spin
    alternation, monotonically increasing stamps, +0.5 m per pair) is
    published until a /map OccupancyGrid is observed (<= ~40 s) -- mirroring a
    live provider streaming frames continuously so a frame that raced ahead of
    the handshake/match window self-heals;
  - /map has exactly one publisher (slam_node's occupancy publisher);
  - the received OccupancyGrid.header.frame_id equals the parameterized map
    frame ("map_custom"), proving the parametrized frame name reached the ROS
    output end to end;
  - the map content is valid (info.width > 0 and a non-empty data payload);
  - /tf_static has zero publishers (FAST-LIO2 publishes no TF);
  - the map -> odom TF edge is observed with parent frame "map_custom"
    (the canonical frame name is authoritative, so the map -> odom parent is
    the parametrized name, NOT "map");
  - /slam/status (transient_local engine diagnostics) disambiguates a failure
    from data that never entered the engine;
  - post_shutdown clean exit of both processes.
"""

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
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_msgs.msg import TFMessage

from slam_interfaces.msg import SystemStatus
from tf_authority import TfAuthorityTracker

PROVIDER_NAMESPACE = "/slam/providers/fastlio2"
MAP_FRAME = "map_custom"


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


def _slam_parameters(source_root: Path) -> dict:
    parameters = {
        "mode": "mapping",
        "max_lateness_ms": 0,
        "optimization_period_ms": 100,
        # Parameterized map frame: FrameNames.map is authoritative. This must
        # match plugins.global_map.params.map_frame so the map_voxel frame name
        # flows to /map and to the map -> odom TF parent frame.
        "frames.map": MAP_FRAME,
        "plugins.source.name": "source",
        "plugins.source.type": "zkyd_mola/RemoteProviderSource",
        "plugins.source.manifest": str(
            source_root / "slam_ros" / "provider_source" / "plugin_description.yaml"
        ),
        "plugins.source.required_capabilities": ["local_map_frames"],
        # RemoteProviderSource parameters: consume the provider under its
        # launch namespace.
        "plugins.source.params.provider_namespace": "slam/providers/fastlio2",
        "plugins.source.params.heartbeat_timeout_ms": 5000,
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
            # End-to-end frame-name parameterization: the global map plugin's
            # frame must match frames.map for the /map message and the
            # map -> odom TF parent to use the parametrized name.
            "plugins.global_map.params.map_frame": MAP_FRAME,
            "plugins.global_map.params.voxel_leaf_size_m": 0.10,
            "plugins.projection.params.resolution_m": 0.10,
            "plugins.projection.params.min_height_m": -1.0,
            "plugins.projection.params.max_height_m": 3.0,
        }
    )
    return parameters


def _provider_parameters() -> dict:
    return {
        "input.odometry_topic": "/map_authority/odometry",
        "input.local_cloud_topic": "/map_authority/cloud",
        "input.odom_frame": "camera_init",
        "input.base_frame": "body",
        "input.cloud_frame": "body",
        "pipeline.sync_window_ms": 50,
        "pipeline.message_timeout_ms": 200,
        "pipeline.keyframe_distance_m": 0.05,
        "pipeline.keyframe_rotation_rad": 0.05,
        "pipeline.keyframe_max_interval_ms": 50,
    }


@pytest.mark.launch_test
def generate_test_description():
    # A fresh domain prevents Fast DDS participants from a just-finished
    # launch test retaining writers on this domain.
    # CTest supplies the same reserved domain to the test and launched nodes.
    source_root = Path(os.environ["ZKYD_MOLA_SOURCE_ROOT"])
    slam_process = launch_ros.actions.LifecycleNode(
        package="slam_node",
        executable="slam_node",
        name="slam_node",
        namespace="",
        output="screen",
        parameters=[_slam_parameters(source_root)],
    )
    provider_process = launch_ros.actions.LifecycleNode(
        package="fastlio2_adapter",
        executable="fastlio2_provider",
        name="fastlio2_provider",
        namespace=PROVIDER_NAMESPACE,
        output="screen",
        parameters=[_provider_parameters()],
    )
    return (
        launch.LaunchDescription(
            [slam_process, provider_process, launch_testing.actions.ReadyToTest()]
        ),
        {"slam_process": slam_process, "provider_process": provider_process},
    )


def _world_cloud() -> list:
    points = []
    for ring in range(5):
        radius = 2.0 + ring * 4.0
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


class TestMapAuthority(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node("map_authority_test")
        cls.change_slam = cls.node.create_client(
            ChangeState, "/slam_node/change_state"
        )
        cls.change_provider = cls.node.create_client(
            ChangeState, f"{PROVIDER_NAMESPACE}/fastlio2_provider/change_state"
        )
        cls.odometry_pub = cls.node.create_publisher(
            Odometry, "/map_authority/odometry", 20
        )
        cls.cloud_pub = cls.node.create_publisher(
            PointCloud2, "/map_authority/cloud", 20
        )
        cls.map_messages = []
        # The parametrized map -> odom TF edge. Note the parent frame is
        # FrameNames.map ("map_custom"), NOT the literal "map": the canonical
        # frame name is authoritative end to end.
        cls.map_to_odom = TfAuthorityTracker(MAP_FRAME, "odom")
        cls.sent_pairs = 0
        # Latest /slam/status message (slam_node's transient_local diagnostics)
        # to distinguish an authority/map error from data never entering the
        # engine.
        cls.status_message = None

        map_qos = QoSProfile(
            depth=1,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
        )

        def on_map(message):
            cls.map_messages.append(message)

        cls.map_subscription = cls.node.create_subscription(
            OccupancyGrid, "/map", on_map, map_qos
        )

        def on_status(message):
            cls.status_message = message

        cls.status_subscription = cls.node.create_subscription(
            SystemStatus,
            "/slam/status",
            on_status,
            QoSProfile(
                depth=1,
                reliability=QoSReliabilityPolicy.RELIABLE,
                durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            ),
        )

        def on_tf(message):
            # Only capture the parametrized map -> odom edge; slam_node is the
            # sole /tf publisher so the edge comes from its single broadcaster.
            for transform in message.transforms:
                if (
                    transform.header.frame_id == MAP_FRAME
                    and transform.child_frame_id == "odom"
                ):
                    stamp_ns = (
                        transform.header.stamp.sec * 1_000_000_000
                        + transform.header.stamp.nanosec
                    )
                    tf_publishers = cls.node.get_publishers_info_by_topic("/tf")
                    if len(tf_publishers) == 1 and tf_publishers[0].endpoint_gid:
                        cls.map_to_odom.observe(
                            transform.header.frame_id,
                            transform.child_frame_id,
                            stamp_ns,
                            bytes(tf_publishers[0].endpoint_gid),
                        )

        cls.tf_subscription = cls.node.create_subscription(
            TFMessage, "/tf", on_tf, QoSProfile(depth=200)
        )
        cls.tf_static_subscription = cls.node.create_subscription(
            TFMessage, "/tf_static", lambda message: None, QoSProfile(depth=50)
        )
        for client in (cls.change_slam, cls.change_provider):
            assert client.wait_for_service(timeout_sec=15.0)

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def _wait(self, predicate, timeout=40.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.05)
            if predicate():
                return True
        return False

    def _transition(self, client, transition_id: int):
        request = ChangeState.Request()
        request.transition.id = transition_id
        future = client.call_async(request)
        self.assertTrue(self._wait(lambda: future.done(), 20.0))
        self.assertIsNotNone(future.result())
        self.assertTrue(future.result().success)

    def _publish_pair(self, stamp_ns: int, x: float):
        self.assertTrue(
            self._wait(
                lambda: self.odometry_pub.get_subscription_count() > 0
                and self.cloud_pub.get_subscription_count() > 0
            )
        )
        stamp = rclpy.time.Time(nanoseconds=stamp_ns).to_msg()
        odometry = Odometry()
        odometry.header = Header(stamp=stamp, frame_id="camera_init")
        odometry.child_frame_id = "body"
        odometry.pose.pose.position.x = x
        odometry.pose.pose.orientation.w = 1.0
        fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(
                name="intensity", offset=12, datatype=PointField.FLOAT32, count=1
            ),
        ]
        cloud = point_cloud2.create_cloud(
            Header(stamp=stamp, frame_id="body"), fields, _world_cloud()
        )
        self.odometry_pub.publish(odometry)
        self.cloud_pub.publish(cloud)
        self.sent_pairs += 1
        # Let the engine ingest this pair before the next one; the streaming
        # loop below keeps a fixed cadence of publish/spin alternation.
        rclpy.spin_once(self.node, timeout_sec=0.05)

    def _publish_stream_until_map(self, timeout=40.0):
        """Publish odometry+cloud pairs end-to-end at a fixed cadence until a
        /map OccupancyGrid message is observed (or the deadline is reached).
        The provider runs before slam and streams continuously, so a frame
        that raced ahead of the handshake/match window self-heals.
        """
        deadline = time.monotonic() + timeout
        previous_stamp_ns = None
        index = 0
        while time.monotonic() < deadline:
            index += 1
            # Strictly-increasing stamp anchored to the live clock (never a
            # synthetic schedule racing ahead of real time, which would trip
            # the freshness "in the future" assertion).
            now_ns = self.node.get_clock().now().nanoseconds
            if previous_stamp_ns is not None and now_ns <= previous_stamp_ns:
                now_ns = previous_stamp_ns + 1
            previous_stamp_ns = now_ns
            # x advances 0.5 m per pair so the pose keeps crossing the
            # keyframe gap and a match progresses the odometry/map revision.
            self._publish_pair(now_ns, float(index) * 0.5)
            if self.map_messages:
                return True
            time.sleep(0.05)
        return False

    def _settle_map_tf(self, timeout=10.0):
        """Let the engine drain any in-flight TF for the just-produced map so
        the map -> odom edge (parent = parametrized frame name) can be observed
        before the fixed assertions below. The /map transient_local message can
        be delivered in the same batch as the TF broadcast; this brief spin
        closes that delivery race."""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.05)
            if self.map_to_odom.authority_count == 1:
                return True
        return False

    def _tf_publisher_count(self):
        return len(self.node.get_publishers_info_by_topic("/tf"))

    def _diagnostics(self):
        status = self.status_message
        status_summary = "no /slam/status message received"
        if status is not None:
            status_summary = (
                f"lifecycle_state={status.lifecycle_state} "
                f"health={status.health} "
                f"accepted_frames={status.accepted_frames} "
                f"trajectory_revision={status.trajectory_revision} "
                f"map_revision={status.map_revision} "
                f"late_frame_dropped={status.late_frame_dropped} "
                f"duplicate_frames_rejected={status.duplicate_frames_rejected}"
            )
        return (
            f"status=[{status_summary}] "
            f"sent_pairs={self.sent_pairs} "
            f"/map_messages={len(self.map_messages)} "
            f"map_to_odom_authority={self.map_to_odom.authority_count} "
            f"map_to_odom_latest_stamp={self.map_to_odom._latest_stamp_ns} "
            f"/tf_publishers={self._tf_publisher_count()} "
            f"/map_publishers={len(self.node.get_publishers_info_by_topic('/map'))}"
        )

    def test_single_map_publisher_with_parameterized_frame(self):
        transition = lifecycle_msgs.msg.Transition
        # Activation mirrors production ordering: the provider comes up first
        # and establishes the handshake (ProviderSessionGate) before slam_node
        # starts consuming. If slam activated first, frames sent before the
        # provider handshake/match window would be permanently dropped.
        self._transition(self.change_provider, transition.TRANSITION_CONFIGURE)
        self._transition(self.change_provider, transition.TRANSITION_ACTIVATE)
        self._transition(self.change_slam, transition.TRANSITION_CONFIGURE)
        self._transition(self.change_slam, transition.TRANSITION_ACTIVATE)

        if not self._publish_stream_until_map():
            # Distinguish a map/authority error from data that never entered
            # the engine: slam_node's transient_local /slam/status is retained.
            self.assertTrue(
                self.status_message is not None,
                "no /map message observed; " + self._diagnostics(),
            )
            self.assertTrue(
                self.status_message.accepted_frames > 0,
                "no frames reached the engine (accepted_frames==0); "
                + self._diagnostics(),
            )
            self.assertTrue(
                self.status_message.trajectory_revision > 0,
                "engine never advanced a trajectory (trajectory_revision==0); "
                + self._diagnostics(),
            )
            self.fail("no /map message observed; " + self._diagnostics())

        # Exactly one /map publisher: slam_node's occupancy publisher is the
        # sole authority.
        map_publishers = self.node.get_publishers_info_by_topic("/map")
        self.assertEqual(len(map_publishers), 1, map_publishers)

        # The parameterized map frame reached the /map message header end to
        # end (map_voxel's map_frame -> MapRevision.frame_id -> OccupancyGrid).
        message = self.map_messages[-1]
        self.assertEqual(
            message.header.frame_id, MAP_FRAME,
            "OccupancyGrid.header.frame_id should be "
            f"{MAP_FRAME!r}, got {message.header.frame_id!r}; "
            + self._diagnostics(),
        )

        # The /map content is a real reconstructed map (not an empty shell).
        self.assertGreater(message.info.width, 0, self._diagnostics())
        self.assertGreater(message.info.height, 0, self._diagnostics())
        self.assertGreater(len(message.data), 0, self._diagnostics())

        # FAST-LIO2 publishes no TF: /tf_static must have zero publishers, and
        # slam_node's single broadcaster is the only /tf publisher.
        self.assertEqual(
            len(self.node.get_publishers_info_by_topic("/tf_static")), 0
        )
        tf_publishers = self.node.get_publishers_info_by_topic("/tf")
        self.assertEqual(len(tf_publishers), 1, tf_publishers)

        # The canonical map -> odom TF parent is the authoritative frame name
        # ("map_custom"), NOT the literal "map". Let any in-flight TF for the
        # just-produced map arrive before asserting.
        self._settle_map_tf()
        self.assertEqual(
            self.map_to_odom.authority_count, 1,
            f"map -> odom edge with parent frame {MAP_FRAME!r} was not observed "
            "from the single broadcaster; " + self._diagnostics(),
        )
        now_ns = self.node.get_clock().now().nanoseconds
        self.map_to_odom.assert_healthy(now_ns, max_age_seconds=5.0)

        self._transition(self.change_slam, transition.TRANSITION_DEACTIVATE)
        self._transition(self.change_slam, transition.TRANSITION_CLEANUP)


@launch_testing.post_shutdown_test()
class TestProcessExit(unittest.TestCase):
    def test_clean_exit(self, proc_info, slam_process, provider_process):
        launch_testing.asserts.assertExitCodes(proc_info, process=slam_process)
        launch_testing.asserts.assertExitCodes(proc_info, process=provider_process)
