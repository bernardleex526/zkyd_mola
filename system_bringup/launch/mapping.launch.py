import json
import math
from pathlib import Path
from types import SimpleNamespace

from robot_profile.extrinsics import extrinsic_parameters

from ament_index_python.packages import PackageNotFoundError
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import EmitEvent
from launch.actions import OpaqueFunction, SetLaunchConfiguration
from launch.actions import ExecuteProcess
from launch.actions import RegisterEventHandler
from launch.actions import TimerAction
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessStart
from launch.events import matches_action
from launch.events import Shutdown as ShutdownEvent
from launch.substitutions import LaunchConfiguration
from launch.substitutions import PythonExpression
from launch_ros.actions import LifecycleNode
from launch_ros.actions import Node
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from launch_ros.parameter_descriptions import ParameterValue
from lifecycle_msgs.msg import Transition


def _package_share() -> Path:
    try:
        return Path(get_package_share_directory("system_bringup"))
    except PackageNotFoundError:
        return Path(__file__).resolve().parents[1]


def _static_transform(name: str, child: str, prefix: str) -> Node:
    return Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name=name,
        arguments=[
            "--x",
            LaunchConfiguration(f"{prefix}_x"),
            "--y",
            LaunchConfiguration(f"{prefix}_y"),
            "--z",
            LaunchConfiguration(f"{prefix}_z"),
            "--roll",
            LaunchConfiguration(f"{prefix}_roll"),
            "--pitch",
            LaunchConfiguration(f"{prefix}_pitch"),
            "--yaw",
            LaunchConfiguration(f"{prefix}_yaw"),
            "--frame-id",
            "base_link",
            "--child-frame-id",
            child,
        ],
        output="screen",
    )



def _calibration(context):
    sensors = {}
    for role in ("lidar", "imu"):
        values = [float(LaunchConfiguration(f"{role}_{axis}").perform(context))
                  for axis in ("x", "y", "z", "roll", "pitch", "yaw")]
        if not all(math.isfinite(value) for value in values):
            raise ValueError(f"{role} calibration must contain finite numbers")
        sensors[role] = {"available": True, "frame": f"{role}_link",
                         "parent_frame": "base_link", "extrinsics": values}
    profile = SimpleNamespace(frames={"base": "base_link"}, sensors=sensors)
    parameters = extrinsic_parameters({"transform_bindings": {
        "base_body": {"parent": "base", "child": "imu"},
        "imu_lidar_translation": {"parent": "imu", "child": "lidar", "format": "translation"},
        "imu_lidar_rotation": {"parent": "imu", "child": "lidar", "format": "rotation_matrix"},
    }}, profile)
    return [SetLaunchConfiguration(f"calibration_{name}", json.dumps(value))
            for name, value in parameters.items()]


def generate_launch_description() -> LaunchDescription:
    share = _package_share()
    use_sim_time = LaunchConfiguration("use_sim_time")
    bag_path = LaunchConfiguration("bag_path")
    output_dir = LaunchConfiguration("output_dir")
    autostart = LaunchConfiguration("autostart")
    rviz = LaunchConfiguration("rviz")
    mode = LaunchConfiguration("mode")
    lidar_topic = LaunchConfiguration("lidar_topic")
    imu_topic = LaunchConfiguration("imu_topic")
    lidar_type = LaunchConfiguration("lidar_type")
    ordered_lidar_topic = LaunchConfiguration("ordered_lidar_topic")
    lidar_reorder_window_ms = LaunchConfiguration("lidar_reorder_window_ms")
    lidar_ordering_queue_depth = LaunchConfiguration("lidar_ordering_queue_depth")
    lidar_ordering_enabled = LaunchConfiguration("lidar_ordering_enabled")
    loop_max_fitness = LaunchConfiguration("loop_max_fitness")
    loop_min_overlap = LaunchConfiguration("loop_min_overlap")
    plugin_deadline_ms = LaunchConfiguration("plugin_deadline_ms")
    shutdown_on_cleanup = LaunchConfiguration("shutdown_on_cleanup")

    arguments = [
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("fastlio_params", default_value=str(share / "config" / "fastlio2_mid360.yaml")),
        DeclareLaunchArgument("bag_path", default_value=""),
        DeclareLaunchArgument(
            "output_dir",
            default_value=str(Path.home() / "zkyd_mola_ws" / "artifacts" / "mapping"),
        ),
        DeclareLaunchArgument("autostart", default_value="true"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("mode", default_value="mapping"),
        DeclareLaunchArgument("lidar_topic", default_value="/livox/lidar"),
        DeclareLaunchArgument("imu_topic", default_value="/livox/imu"),
        DeclareLaunchArgument("lidar_type", default_value="1"),
        DeclareLaunchArgument("lidar_timestamp_unit", default_value="3"),
        DeclareLaunchArgument(
            "ordered_lidar_topic", default_value="/zkyd_mola/lidar_ordered"
        ),
        DeclareLaunchArgument("lidar_reorder_window_ms", default_value="0.0"),
        DeclareLaunchArgument("lidar_ordering_queue_depth", default_value="100"),
        DeclareLaunchArgument("lidar_ordering_enabled", default_value="false"),
        DeclareLaunchArgument("loop_max_fitness", default_value="0.35"),
        DeclareLaunchArgument("loop_min_overlap", default_value="0.30"),
        DeclareLaunchArgument("plugin_deadline_ms", default_value="1000"),
        DeclareLaunchArgument("shutdown_on_cleanup", default_value="false"),
    ]
    for prefix in ("lidar", "imu"):
        for axis in ("x", "y", "z", "roll", "pitch", "yaw"):
            arguments.append(
                DeclareLaunchArgument(f"{prefix}_{axis}", default_value="0.0")
            )

    fastlio = Node(
        package="fast_lio",
        executable="fastlio_mapping",
        name="fastlio2",
        parameters=[
            LaunchConfiguration("fastlio_params"),
            {
                "use_sim_time": use_sim_time,
                "common.lid_topic": PythonExpression(
                    [
                        "'",
                        ordered_lidar_topic,
                        "' if '",
                        lidar_ordering_enabled,
                        "' == 'true' else '",
                        lidar_topic,
                        "'",
                    ]
                ),
                "common.imu_topic": imu_topic,
                "pcd_save.pcd_save_en": False,
                "publish.scan_bodyframe_pub_en": True,
                "publish.scan_publish_en": True,
                "mapping.extrinsic_est_en": False,
                "mapping.extrinsic_T": ParameterValue(LaunchConfiguration("calibration_imu_lidar_translation")),
                "mapping.extrinsic_R": ParameterValue(LaunchConfiguration("calibration_imu_lidar_rotation")),
                "preprocess.lidar_type": ParameterValue(lidar_type, value_type=int),
                "preprocess.timestamp_unit": ParameterValue(LaunchConfiguration("lidar_timestamp_unit"), value_type=int),
            },
        ],
        output="screen",
    )
    lidar_ordering = Node(
        package="fastlio2_adapter",
        executable="lidar_ordering_node",
        name="lidar_ordering",
        parameters=[
            {
                "input_topic": lidar_topic,
                "output_topic": ordered_lidar_topic,
                "reorder_window_ms": ParameterValue(
                    lidar_reorder_window_ms, value_type=float
                ),
                "queue_depth": ParameterValue(
                    lidar_ordering_queue_depth, value_type=int
                ),
            }
        ],
        output="screen",
        condition=IfCondition(lidar_ordering_enabled),
    )
    slam = LifecycleNode(
        package="slam_node",
        executable="slam_node",
        name="slam_node",
        namespace="",
        parameters=[
            str(share / "config" / "slam_mapping.yaml"),
            {
                "use_sim_time": use_sim_time,
                "mode": mode,
                "plugin_deadline_ms": ParameterValue(
                    plugin_deadline_ms, value_type=int
                ),
                "loop_max_fitness": ParameterValue(
                    loop_max_fitness, value_type=float
                ),
                "loop_min_overlap": ParameterValue(
                    loop_min_overlap, value_type=float
                ),
                "session.output_dir": output_dir,
                "plugins.source.params.t_base_body": ParameterValue(LaunchConfiguration("calibration_base_body")),
                "plugins.source.params.t_base_cloud": ParameterValue(LaunchConfiguration("calibration_base_body")),
                "plugins.source.params.cloud_frame": "imu_link",
                "plugins.source.params.observation_origin_in_cloud": ParameterValue(LaunchConfiguration("calibration_imu_lidar_translation")),
            },
        ],
        output="screen",
    )

    configure = EmitEvent(
        event=ChangeState(
            lifecycle_node_matcher=matches_action(slam),
            transition_id=Transition.TRANSITION_CONFIGURE,
        ),
        condition=IfCondition(autostart),
    )
    configure_after_start = RegisterEventHandler(
        OnProcessStart(
            target_action=slam,
            on_start=[TimerAction(period=1.0, actions=[configure])],
        )
    )
    activate_when_inactive = RegisterEventHandler(
        OnStateTransition(
            target_lifecycle_node=slam,
            start_state="configuring",
            goal_state="inactive",
            entities=[
                EmitEvent(
                    event=ChangeState(
                        lifecycle_node_matcher=matches_action(slam),
                        transition_id=Transition.TRANSITION_ACTIVATE,
                    ),
                    condition=IfCondition(autostart),
                )
            ],
        )
    )
    shutdown_after_cleanup = RegisterEventHandler(
        OnStateTransition(
            target_lifecycle_node=slam,
            start_state="cleaningup",
            goal_state="unconfigured",
            entities=[EmitEvent(event=ShutdownEvent(reason="cleanup requested"))],
            handle_once=True,
        ),
        condition=IfCondition(shutdown_on_cleanup),
    )

    bag_play = ExecuteProcess(
        cmd=["ros2", "bag", "play", bag_path, "--clock"],
        name="mapping_bag_play",
        output="screen",
        condition=IfCondition(PythonExpression(["'", bag_path, "' != ''"])),
    )
    start_bag_when_active = RegisterEventHandler(
        OnStateTransition(
            target_lifecycle_node=slam,
            start_state="activating",
            goal_state="active",
            entities=[bag_play],
            handle_once=True,
        )
    )
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="mapping_rviz",
        arguments=["-d", str(share / "rviz" / "mapping.rviz")],
        parameters=[{"use_sim_time": use_sim_time}],
        condition=IfCondition(rviz),
        output="screen",
    )

    return LaunchDescription(
        arguments
        + [
            OpaqueFunction(function=_calibration),
            _static_transform("base_to_lidar_static_tf", "lidar_link", "lidar"),
            _static_transform("base_to_imu_static_tf", "imu_link", "imu"),
            lidar_ordering,
            fastlio,
            slam,
            configure_after_start,
            activate_when_inactive,
            shutdown_after_cleanup,
            start_bag_when_active,
            rviz_node,
        ]
    )
