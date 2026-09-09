import importlib.util
import os
import signal
import subprocess
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
import rclpy
import yaml
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, ExecuteProcess, RegisterEventHandler
from launch.utilities import perform_substitutions
from launch_ros.actions import LifecycleNode, Node
from launch_ros.event_handlers import OnStateTransition
from lifecycle_msgs.msg import State, Transition
from lifecycle_msgs.srv import ChangeState, GetState
from nav_msgs.msg import OccupancyGrid, Odometry
from rcl_interfaces.srv import GetParameters
from rclpy.parameter import parameter_value_to_python
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_msgs.msg import TFMessage


def workspace_root() -> Path:
    return Path(os.environ.get("ZKYD_MOLA_WS", "/home/bernardx526/zkyd_mola_ws"))


def source_root() -> Path:
    return Path(os.environ.get("ZKYD_MOLA_SOURCE_ROOT", "/mnt/d/slam/zkyd_mola"))


def load_mapping_launch():
    launch_path = source_root() / "system_bringup" / "launch" / "mapping.launch.py"
    spec = importlib.util.spec_from_file_location("zkyd_mapping_launch", launch_path)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_livox_driver_is_discovered_as_a_ros_ament_package() -> None:
    vendor = workspace_root() / "src" / "vendor" / "livox_ros_driver2"
    if not vendor.is_dir():
        pytest.skip(f"Livox vendor workspace is not available: {vendor}")
    result = subprocess.run(
        ["colcon", "list", "--base-paths", str(vendor)],
        check=True,
        capture_output=True,
        text=True,
    )

    packages = {line.split("\t", 1)[0]: line for line in result.stdout.splitlines()}
    assert packages["livox_ros_driver2"].endswith("(ros.ament_cmake)")


def test_mapping_launch_exposes_operator_contract_and_process_graph() -> None:
    description = load_mapping_launch().generate_launch_description()
    entities = list(description.entities)

    arguments = {
        entity.name for entity in entities if isinstance(entity, DeclareLaunchArgument)
    }
    assert {
        "use_sim_time",
        "fastlio_params",
        "bag_path",
        "output_dir",
        "autostart",
        "rviz",
        "mode",
        "lidar_topic",
        "imu_topic",
        "lidar_type",
        "ordered_lidar_topic",
        "lidar_reorder_window_ms",
        "lidar_ordering_queue_depth",
        "lidar_ordering_enabled",
        "loop_max_fitness",
        "loop_min_overlap",
        "shutdown_on_cleanup",
    } <= arguments

    nodes = [entity for entity in entities if isinstance(entity, Node)]
    node_kinds = [(node.node_package, node.node_executable) for node in nodes]
    assert node_kinds.count(("fast_lio", "fastlio_mapping")) == 1
    assert node_kinds.count(("fastlio2_adapter", "lidar_ordering_node")) == 1
    assert node_kinds.count(("slam_node", "slam_node")) == 1
    assert (
        sum(kind == ("tf2_ros", "static_transform_publisher") for kind in node_kinds)
        == 2
    )
    assert any(
        isinstance(node, LifecycleNode)
        for node in nodes
        if node.node_package == "slam_node"
    )

    context = LaunchContext()
    context.launch_configurations["bag_path"] = "/tmp/input_bag"
    top_level_commands = [
        [perform_substitutions(context, token) for token in process.cmd]
        for process in entities
        if isinstance(process, ExecuteProcess) and not isinstance(process, Node)
    ]
    assert top_level_commands == []

    deferred_processes = [
        child
        for entity in entities
        if isinstance(entity, RegisterEventHandler)
        and isinstance(entity.event_handler, OnStateTransition)
        for child in entity.event_handler.entities
        if isinstance(child, ExecuteProcess) and not isinstance(child, Node)
    ]
    deferred_commands = [
        [perform_substitutions(context, token) for token in process.cmd]
        for process in deferred_processes
    ]
    assert ["ros2", "bag", "play"] in [command[:3] for command in deferred_commands]


def test_mapping_configs_wire_adapter_and_disable_upstream_pcd() -> None:
    bringup = source_root() / "system_bringup" / "config"
    fastlio = yaml.safe_load((bringup / "fastlio2_mid360.yaml").read_text())["/**"][
        "ros__parameters"
    ]
    assert fastlio["common"]["lid_topic"] == "/livox/lidar"
    assert fastlio["common"]["imu_topic"] == "/livox/imu"
    assert fastlio["publish"]["scan_bodyframe_pub_en"] is True
    assert fastlio["pcd_save"]["pcd_save_en"] is False

    slam = yaml.safe_load((bringup / "slam_mapping.yaml").read_text())["slam_node"][
        "ros__parameters"
    ]
    source = slam["plugins"]["source"]
    assert source["type"] == "zkyd_mola/FastLio2Adapter"
    assert source["params"]["odometry_topic"] == "/Odometry"
    assert source["params"]["local_cloud_topic"] == "/cloud_registered_body"
    assert source["params"]["odom_frame"] == "odom"
    assert source["params"]["base_frame"] == "base_link"


def test_bringup_manifest_owns_selected_runtime_plugins() -> None:
    manifest = ET.parse(source_root() / "system_bringup" / "package.xml").getroot()
    dependencies = {
        element.text for element in manifest.findall("exec_depend") if element.text
    }

    assert {
        "backend_gtsam",
        "detector_scancontext",
        "fastlio2_adapter",
        "map_voxel",
        "projection_occupancy",
        "registration_open3d",
    } <= dependencies
    assert manifest.findtext("license") == "MIT"


def wait_until(probe, predicate, timeout: float = 30.0) -> bool:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        rclpy.spin_once(probe, timeout_sec=0.1)
        if predicate():
            return True
    return False


def call_service(probe, service_type, name: str, request):
    client = probe.create_client(service_type, name)
    assert client.wait_for_service(timeout_sec=20.0), f"service unavailable: {name}"
    future = client.call_async(request)
    rclpy.spin_until_future_complete(probe, future, timeout_sec=20.0)
    assert future.done() and future.result() is not None, f"service failed: {name}"
    return future.result()


@pytest.mark.skipif(
    os.environ.get("ZKYD_MOLA_RUN_LAUNCH_TESTS") != "1",
    reason="requires the built ROS workspace",
)
def test_mapping_launch_starts_real_stack_and_shuts_down_cleanly(tmp_path) -> None:
    preset = yaml.safe_load((source_root() / "system_bringup/config/fastlio2_mid360.yaml").read_text())
    parameters = preset["/**"]["ros__parameters"]
    parameters["publish"]["scan_publish_en"] = False
    parameters["publish"]["scan_bodyframe_pub_en"] = False
    parameters["pcd_save"]["pcd_save_en"] = True
    alternate = tmp_path / "alternate.yaml"
    alternate.write_text(yaml.safe_dump(preset))
    command = [
        "ros2",
        "launch",
        "system_bringup",
        "mapping.launch.py",
        "use_sim_time:=false",
        "autostart:=true",
        "rviz:=false",
        f"fastlio_params:={alternate}",
    ]
    process = subprocess.Popen(
        command,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        start_new_session=True,
    )
    output = ""
    failure = None
    rclpy.init()
    probe = rclpy.create_node("mapping_launch_test_probe")
    try:
        assert wait_until(
            probe,
            lambda: {"fastlio2", "slam_node"} <= set(probe.get_node_names()),
        )

        slam_parameter_request = GetParameters.Request()
        slam_parameter_request.names = [
            "plugins.source.manifest",
            "plugins.source.type",
            "plugins.detector.manifest",
            "plugins.registration.manifest",
            "plugins.backend.manifest",
            "plugins.global_map.manifest",
            "plugins.projection.manifest",
        ]
        slam_parameter_response = call_service(
            probe,
            GetParameters,
            "/slam_node/get_parameters",
            slam_parameter_request,
        )
        slam_parameter_values = [
            parameter_value_to_python(value) for value in slam_parameter_response.values
        ]
        assert slam_parameter_values == [
            "package://fastlio2_adapter/plugin_description.yaml",
            "zkyd_mola/FastLio2Adapter",
            "package://detector_scancontext/plugin_description.yaml",
            "package://registration_open3d/plugin_description.yaml",
            "package://backend_gtsam/plugin_description.yaml",
            "package://map_voxel/plugin_description.yaml",
            "package://projection_occupancy/plugin_description.yaml",
        ]

        assert wait_until(
            probe,
            lambda: call_service(
                probe,
                GetState,
                "/slam_node/get_state",
                GetState.Request(),
            ).current_state.id
            == State.PRIMARY_STATE_ACTIVE,
        )

        parameter_request = GetParameters.Request()
        parameter_request.names = [
        "common.lid_topic",
            "common.imu_topic",
            "publish.scan_bodyframe_pub_en",
            "publish.scan_publish_en",
            "pcd_save.pcd_save_en",
        ]
        parameter_response = call_service(
            probe,
            GetParameters,
            "/fastlio2/get_parameters",
            parameter_request,
        )
        assert [
            parameter_value_to_python(value) for value in parameter_response.values
        ] == [
            "/livox/lidar",
            "/livox/imu",
            True,
            True,
            False,
        ]

        assert wait_until(
            probe,
            lambda: any(
                endpoint.node_name == "fastlio2"
                for endpoint in probe.get_publishers_info_by_topic("/Odometry")
            ),
        )
        assert any(
            endpoint.node_name == "fastlio2"
            for endpoint in probe.get_publishers_info_by_topic("/cloud_registered_body")
        )
        assert any(
            endpoint.node_name == "fastlio2"
            for endpoint in probe.get_subscriptions_info_by_topic("/livox/lidar")
        )
        assert any(
            endpoint.node_name == "fastlio2"
            for endpoint in probe.get_subscriptions_info_by_topic("/livox/imu")
        )

        observed_transforms = set()
        observed_map = None
        observed_points = None

        def receive_tf(message: TFMessage) -> None:
            for transform in message.transforms:
                observed_transforms.add(
                    (transform.header.frame_id, transform.child_frame_id)
                )

        def receive_map(message: OccupancyGrid) -> None:
            nonlocal observed_map
            observed_map = message

        def receive_points(message: PointCloud2) -> None:
            nonlocal observed_points
            observed_points = message

        transient_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        tf_qos = QoSProfile(
            depth=100,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        subscriptions = [
            probe.create_subscription(TFMessage, "/tf", receive_tf, tf_qos),
            probe.create_subscription(
                OccupancyGrid, "/map", receive_map, transient_qos
            ),
            probe.create_subscription(
                PointCloud2, "/slam/map_points", receive_points, transient_qos
            ),
        ]
        odometry_publisher = probe.create_publisher(Odometry, "/Odometry", 20)
        cloud_publisher = probe.create_publisher(
            PointCloud2, "/cloud_registered_body", 20
        )
        assert wait_until(
            probe,
            lambda: odometry_publisher.get_subscription_count() > 0
            and cloud_publisher.get_subscription_count() > 0,
        )

        fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(
                name="intensity",
                offset=12,
                datatype=PointField.FLOAT32,
                count=1,
            ),
        ]
        initial_stamp = probe.get_clock().now().nanoseconds
        for index in range(4):
            stamp = Time(nanoseconds=initial_stamp + index * 200_000_000).to_msg()
            odometry = Odometry()
            odometry.header.stamp = stamp
            odometry.header.frame_id = "camera_init"
            odometry.child_frame_id = "body"
            odometry.pose.pose.position.x = index * 1.1
            odometry.pose.pose.orientation.w = 1.0
            for diagonal in (0, 7, 14, 21, 28, 35):
                odometry.pose.covariance[diagonal] = 0.1
            cloud = point_cloud2.create_cloud(
                Header(stamp=stamp, frame_id="body"),
                fields,
                [
                    (0.0, 0.0, 0.0, 10.0),
                    (0.4, 0.0, 0.1, 20.0),
                    (0.0, 0.4, 0.2, 30.0),
                ],
            )
            odometry_publisher.publish(odometry)
            cloud_publisher.publish(cloud)
            for _ in range(3):
                rclpy.spin_once(probe, timeout_sec=0.1)

        assert wait_until(
            probe,
            lambda: observed_map is not None
            and observed_points is not None
            and ("map", "odom") in observed_transforms
            and ("odom", "base_link") in observed_transforms,
        )
        assert observed_map.header.frame_id == "map"
        assert observed_map.info.width * observed_map.info.height == len(
            observed_map.data
        )
        assert observed_map.data
        assert observed_points.header.frame_id == "map"
        assert observed_points.width > 0

        deactivate_request = ChangeState.Request()
        deactivate_request.transition.id = Transition.TRANSITION_DEACTIVATE
        deactivate_response = call_service(
            probe,
            ChangeState,
            "/slam_node/change_state",
            deactivate_request,
        )
        assert deactivate_response.success
        inactive_deadline = time.monotonic() + 1.0
        while time.monotonic() < inactive_deadline:
            rclpy.spin_once(probe, timeout_sec=0.1)
        final_state = call_service(
            probe, GetState, "/slam_node/get_state", GetState.Request()
        )
        assert final_state.current_state.id == State.PRIMARY_STATE_INACTIVE

        for subscription in subscriptions:
            probe.destroy_subscription(subscription)
        probe.destroy_publisher(odometry_publisher)
        probe.destroy_publisher(cloud_publisher)
    except BaseException as exception:  # Preserve logs for launch failures.
        failure = exception
    finally:
        probe.destroy_node()
        rclpy.shutdown()
        if process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
        try:
            output, _ = process.communicate(timeout=30.0)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            output, _ = process.communicate(timeout=10.0)

    if failure is not None:
        raise AssertionError(
            f"{failure}\nlaunch output:\n{output[-6000:]}"
        ) from failure
    assert process.returncode == 0, output[-6000:]


def test_legacy_mapping_binds_body_and_lidar_calibration():
    import math
    from launch_ros.parameter_descriptions import ParameterValue
    from launch.substitutions import LaunchConfiguration

    context = LaunchContext()
    for role in ("lidar", "imu"):
        for axis in ("x", "y", "z", "roll", "pitch", "yaw"):
            context.launch_configurations[f"{role}_{axis}"] = "0.0"
    context.launch_configurations.update(imu_x="1.0", imu_yaw=str(math.pi / 2),
                                         lidar_x="1.0", lidar_y="0.2", lidar_yaw=str(math.pi / 2))
    for action in load_mapping_launch()._calibration(context):
        action.execute(context)
    def value(name):
        return ParameterValue(LaunchConfiguration(f"calibration_{name}")).evaluate(context)
    assert value("base_body") == pytest.approx([1., 0., 0., 0., 0., math.sin(math.pi / 4), math.cos(math.pi / 4)])
    assert value("imu_lidar_translation") == pytest.approx([.2, 0., 0.])
    assert value("imu_lidar_rotation") == pytest.approx([1., 0., 0., 0., 1., 0., 0., 0., 1.])
