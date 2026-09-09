"""Launch-level TF authority test for the phase 2C canonical TF chain.

Independent processes (fastlio2_provider + slam_node with
RemoteProviderSource) on an explicit ROS_DOMAIN_ID. Asserts:

  - activation mirrors production ordering (provider first, then slam);
  - the test publishes a continuous odometry+cloud stream (fixed cadence,
    publish/spin alternation) until both canonical TF edges are observed,
    matching a production provider streaming frames continuously so a frame
    that raced ahead of the handshake/match window self-heals;
  - /tf has exactly one publisher (slam_node's single broadcaster);
  - /tf_static has zero publishers (FAST-LIO2 publishes no TF);
  - map -> odom and odom -> base_link are each observed with exactly one
    publisher GID, and it is the same GID (the slam_node broadcaster);
  - odom -> base_link stamps advance monotonically;
  - /slam/status (transient_local engine diagnostics) disambiguates a true
    authority error from frames never entering the engine.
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
from nav_msgs.msg import Odometry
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
            "plugins.global_map.params.voxel_leaf_size_m": 0.10,
            "plugins.projection.params.resolution_m": 0.10,
            "plugins.projection.params.min_height_m": -1.0,
            "plugins.projection.params.max_height_m": 3.0,
        }
    )
    return parameters


def _provider_parameters() -> dict:
    return {
        "input.odometry_topic": "/tf_authority/odometry",
        "input.local_cloud_topic": "/tf_authority/cloud",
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


class TestCanonicalTfAuthority(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node("tf_authority_test")
        cls.change_slam = cls.node.create_client(
            ChangeState, "/slam_node/change_state"
        )
        cls.change_provider = cls.node.create_client(
            ChangeState, f"{PROVIDER_NAMESPACE}/fastlio2_provider/change_state"
        )
        cls.odometry_pub = cls.node.create_publisher(
            Odometry, "/tf_authority/odometry", 20
        )
        cls.cloud_pub = cls.node.create_publisher(
            PointCloud2, "/tf_authority/cloud", 20
        )
        cls.map_to_odom = TfAuthorityTracker("map", "odom")
        cls.odom_to_base = TfAuthorityTracker("odom", "base_link")
        cls.same_gid_edges = None
        cls.tf_received = 0
        cls.sent_pairs = 0
        # Latest /slam/status message (slam_node's transient_local
        # diagnostics) so that a failure can distinguish an authority error
        # from data that never entered the engine.
        cls.status_message = None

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
            cls.tf_received += 1
            # Humble's rclpy delivers only the message to a subscription
            # callback: the per-message info (and its publisher_gid) is not a
            # second callback argument. Canonical TF authority is instead
            # recovered through discovery: slam_node is the sole /tf
            # publisher, so both canonical edges must originate from that one
            # GID. If /tf ever reports a second publisher, no observation is
            # recorded and the assertions below fail.
            tf_publishers = cls.node.get_publishers_info_by_topic("/tf")
            if len(tf_publishers) != 1:
                return
            gid = bytes(tf_publishers[0].endpoint_gid)
            if not gid:
                return
            for transform in message.transforms:
                tracker = None
                if (
                    transform.header.frame_id == "map"
                    and transform.child_frame_id == "odom"
                ):
                    tracker = cls.map_to_odom
                elif (
                    transform.header.frame_id == "odom"
                    and transform.child_frame_id == "base_link"
                ):
                    tracker = cls.odom_to_base
                if tracker is None:
                    continue
                stamp_ns = (
                    transform.header.stamp.sec * 1_000_000_000
                    + transform.header.stamp.nanosec
                )
                tracker.observe(
                    transform.header.frame_id,
                    transform.child_frame_id,
                    stamp_ns,
                    gid,
                )
                if (
                    tracker is cls.map_to_odom
                    and cls.map_to_odom.authority_count == 1
                    and cls.odom_to_base.authority_count == 1
                    and gid
                ):
                    cls.same_gid_edges = gid

        cls.tf_subscription = cls.node.create_subscription(
            TFMessage, "/tf", on_tf, QoSProfile(depth=200)
        )
        cls.tf_static_subscription = cls.node.create_subscription(
            TFMessage, "/tf_static", lambda message: None,
            QoSProfile(depth=50),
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

    def _publish_stream_until_both_edges(self, timeout=40.0):
        """Publish odometry+cloud pairs end-to-end at a fixed cadence until
        both canonical TF edges are observed (matching production: a provider
        that runs before slam and streams continuously, so frames that
        arrive before the handshake/match window are later self-healed).

        Explicitly NOT a fixed-N-then-silence scheme: publishing continues
        continuously until both edges are seen or the deadline is reached.
        """
        deadline = time.monotonic() + timeout
        previous_stamp_ns = None
        index = 0
        while time.monotonic() < deadline:
            index += 1
            # Each pair uses a strictly-increasing stamp anchored to the live
            # clock (never a synthetic schedule that races ahead of real time,
            # which would trip the freshness "in the future" assertion).
            now_ns = self.node.get_clock().now().nanoseconds
            if previous_stamp_ns is not None and now_ns <= previous_stamp_ns:
                now_ns = previous_stamp_ns + 1
            previous_stamp_ns = now_ns
            # x advances 0.5 m per pair so the pose keeps crossing the
            # keyframe gap and a match progresses the odometry
            # (map -> odom accumulates as the backend processes the stream).
            self._publish_pair(now_ns, float(index) * 0.5)
            if (
                self.map_to_odom.authority_count == 1
                and self.odom_to_base.authority_count == 1
                and self.same_gid_edges is not None
            ):
                return True
            time.sleep(0.05)
        return False

    def _tf_publisher_count(self):
        return len(self.node.get_publishers_info_by_topic("/tf"))

    def _settle_odom_to_base_watermark(self, stable_seconds=0.5, timeout=10.0):
        """Let the engine drain any in-flight TF for the just-streamed frames
        so the odom -> base_link watermark stops advancing before the
        out-of-order regression below captures its baseline. Without this, the
        engine's async catch-up can publish a newer stamp right after the
        baseline is read and wrongly fail the watermark test."""
        deadline = time.monotonic() + timeout
        last_stamp = self.odom_to_base._latest_stamp_ns
        last_change = time.monotonic()
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.05)
            current = self.odom_to_base._latest_stamp_ns
            if current != last_stamp:
                last_stamp = current
                last_change = time.monotonic()
            elif time.monotonic() - last_change >= stable_seconds:
                return True
        return True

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
            f"map_to_odom_authority={self.map_to_odom.authority_count} "
            f"odom_to_base_authority={self.odom_to_base.authority_count} "
            f"map_to_odom_latest_stamp={self.map_to_odom._latest_stamp_ns} "
            f"odom_to_base_latest_stamp={self.odom_to_base._latest_stamp_ns} "
            f"/tf_publishers={self._tf_publisher_count()}"
        )

    def test_single_authority_for_both_canonical_edges(self):
        transition = lifecycle_msgs.msg.Transition
        # Activation mirrors production ordering: the provider comes up first
        # and establishes the handshake (ProviderSessionGate) before slam_node
        # starts consuming. If slam activated first, frames sent before the
        # provider handshake/match window would be permanently dropped and the
        # map -> odom edge would never appear (accepted_frames == 0).
        self._transition(self.change_provider, transition.TRANSITION_CONFIGURE)
        self._transition(self.change_provider, transition.TRANSITION_ACTIVATE)
        self._transition(self.change_slam, transition.TRANSITION_CONFIGURE)
        self._transition(self.change_slam, transition.TRANSITION_ACTIVATE)

        # Continuous stream (publish + spin alternated at a fixed cadence)
        # until both canonical TF edges are observed; this mirrors a live
        # provider that streams frames continuously and lets a frame that
        # raced ahead of the handshake/match window self-heal. We do NOT stop
        # after a fixed N pairs and idle -- that is precisely the broken
        # scheme that dropped all frames before the window opened.
        if not self._publish_stream_until_both_edges():
            # Distinguish an authority error from data that never entered the
            # engine: slam_node's transient_local /slam/status is retained, so
            # even a quiet test can read the engine-side counters.
            self.assertTrue(
                self.status_message is not None,
                "canonical TF edges not both observed; "
                + self._diagnostics(),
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
            self.fail("canonical TF edges were not both observed; " + self._diagnostics())

        # Both edges observed: stop the continuous stream before the fixed
        # assertions below.
        # slam_node's single broadcaster is the only /tf publisher: the
        # FAST-LIO2 provider must publish zero TF.
        tf_publishers = self.node.get_publishers_info_by_topic("/tf")
        self.assertEqual(len(tf_publishers), 1, tf_publishers)
        self.assertEqual(
            len(self.node.get_publishers_info_by_topic("/tf_static")), 0
        )

        now_ns = self.node.get_clock().now().nanoseconds
        self.map_to_odom.assert_healthy(now_ns, max_age_seconds=5.0)
        self.odom_to_base.assert_healthy(now_ns, max_age_seconds=5.0)
        # Both edges come from the same broadcaster GID.
        self.assertIsNotNone(self.same_gid_edges)
        self.assertEqual(
            self.same_gid_edges, bytes(tf_publishers[0].endpoint_gid)
        )

        # Out-of-order canonical odometry must not move the TF backwards:
        # publish an older stamp and confirm the edge watermark stays put.
        # Ensure the engine has drained its in-flight TF first so the baseline
        # is stable.
        self._settle_odom_to_base_watermark()
        older = self.odom_to_base._latest_stamp_ns
        self._publish_pair(older - 1_000_000_000, -1.0)
        rclpy.spin_once(self.node, timeout_sec=0.5)
        self.assertEqual(self.odom_to_base._latest_stamp_ns, older)

        self._transition(self.change_slam, transition.TRANSITION_DEACTIVATE)
        self._transition(self.change_slam, transition.TRANSITION_CLEANUP)
        self.assertTrue(self.tf_received > 0)


@launch_testing.post_shutdown_test()
class TestProcessExit(unittest.TestCase):
    def test_clean_exit(self, proc_info, slam_process, provider_process):
        launch_testing.asserts.assertExitCodes(proc_info, process=slam_process)
        launch_testing.asserts.assertExitCodes(proc_info, process=provider_process)
