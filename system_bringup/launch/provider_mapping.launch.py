from pathlib import Path

import yaml
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, OpaqueFunction, RegisterEventHandler, TimerAction
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessStart
from launch.events import Shutdown as ShutdownEvent, matches_action
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import LifecycleNode, Node
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from launch_ros.parameter_descriptions import ParameterValue
from lifecycle_msgs.msg import Transition
from robot_profile.capability import validate_files
from robot_profile.extrinsics import extrinsic_parameters


def _share() -> Path:
    try:
        return Path(get_package_share_directory("system_bringup"))
    except PackageNotFoundError:
        return Path(__file__).resolve().parents[1]


def _load_manifest(path: str, profile_path: str):
    source = Path(path).expanduser().resolve()
    data = yaml.safe_load(source.read_text(encoding="utf-8"))
    provider = data.get("provider") if isinstance(data, dict) else None
    required = {"id", "mode", "namespace", "algorithm", "adapter", "capabilities", "required_robot_capabilities"}
    if not isinstance(provider, dict) or not required.issubset(provider):
        raise RuntimeError(f"invalid provider manifest: {source}")
    if provider["mode"] != "mapping":
        raise RuntimeError("provider manifest is not a mapping provider")
    if not all(str(provider["algorithm"].get(k, "")).strip() for k in ("package", "executable", "name")):
        raise RuntimeError("provider.algorithm package/executable/name are required")
    if provider["adapter"].get("enabled", True) and not all(
        str(provider["adapter"].get(k, "")).strip() for k in ("package", "executable", "name")
    ):
        raise RuntimeError("enabled provider.adapter package/executable/name are required")
    profile, _ = validate_files(profile_path, path, "mapping")
    return profile, provider


def _typed(value, kind):
    types = {"int": int, "float": float, "bool": bool, "string": str}
    if kind not in types:
        raise RuntimeError(f"unsupported launch binding type: {kind}")
    return ParameterValue(value, value_type=types[kind])


def _frame_parameters(spec: dict, profile) -> dict:
    result = {}
    for parameter_name, frame_role in spec.get("frame_bindings", {}).items():
        role = str(frame_role)
        if role not in profile.frames:
            raise RuntimeError(f"unknown robot profile frame role: {role}")
        result[str(parameter_name)] = profile.frames[role]
    result.update(extrinsic_parameters(spec, profile))
    return result


def _provider_actions(context, *args, **kwargs):
    del args, kwargs
    share = _share()
    manifest_path = LaunchConfiguration("provider_manifest").perform(context)
    profile, provider_spec = _load_manifest(
        manifest_path, LaunchConfiguration("robot_profile").perform(context)
    )
    namespace = "/" + str(provider_spec["namespace"]).strip("/")
    algorithm_spec = provider_spec["algorithm"]
    adapter_spec = provider_spec["adapter"]
    use_sim_time = LaunchConfiguration("use_sim_time")
    autostart = LaunchConfiguration("autostart")

    parameter_files = []
    for item in algorithm_spec.get("parameter_files", []):
        path = Path(str(item))
        parameter_files.append(str(path if path.is_absolute() else share / "config" / path))
    algorithm_parameters = {
        "use_sim_time": use_sim_time,
        **algorithm_spec.get("parameters", {}),
        **_frame_parameters(algorithm_spec, profile),
    }
    for name, binding in algorithm_spec.get("parameter_bindings", {}).items():
        algorithm_parameters[name] = _typed(
            LaunchConfiguration(binding["launch_argument"]), binding.get("type", "string")
        )
    remaps = []
    for source, target in algorithm_spec.get("remappings", {}).items():
        destination = str(target)
        if not destination.startswith("/"):
            destination = f"{namespace}/{destination}"
        remaps.append((str(source), destination))
    algorithm_class = LifecycleNode if algorithm_spec.get("lifecycle", False) else Node
    algorithm = algorithm_class(
        package=algorithm_spec["package"], executable=algorithm_spec["executable"],
        name=algorithm_spec["name"], namespace=namespace,
        parameters=parameter_files + [algorithm_parameters], remappings=remaps, output="screen",
    )

    profile_node = Node(
        package="robot_profile", executable="robot_profile_node", name="robot_profile",
        parameters=[{
            "profile_path": LaunchConfiguration("robot_profile"),
            "publish_sensor_static_tf": _typed(LaunchConfiguration("publish_sensor_static_tf"), "bool"),
            "use_sim_time": use_sim_time,
        }], output="screen",
    )
    auxiliary_nodes = []
    for auxiliary_spec in provider_spec.get("auxiliary_nodes", []):
        parameters = {
            "use_sim_time": use_sim_time,
            **auxiliary_spec.get("parameters", {}),
            **_frame_parameters(auxiliary_spec, profile),
        }
        for name, binding in auxiliary_spec.get("parameter_bindings", {}).items():
            parameters[name] = _typed(
                LaunchConfiguration(binding["launch_argument"]), binding.get("type", "string")
            )
        auxiliary_nodes.append(Node(
            package=auxiliary_spec["package"], executable=auxiliary_spec["executable"],
            name=auxiliary_spec["name"], namespace=auxiliary_spec.get("namespace", ""),
            parameters=[parameters], output="screen",
        ))

    adapter_actions = []
    if adapter_spec.get("enabled", True):
        adapter_parameters = {
            "use_sim_time": use_sim_time,
            **adapter_spec.get("parameters", {}),
            **_frame_parameters(adapter_spec, profile),
        }
        adapter_lifecycle = adapter_spec.get("lifecycle", True)
        adapter_class = LifecycleNode if adapter_lifecycle else Node
        adapter = adapter_class(
            package=adapter_spec["package"], executable=adapter_spec["executable"],
            name=adapter_spec["name"], namespace=namespace,
            parameters=[adapter_parameters], output="screen",
        )
        stream_provider = adapter
        stream_lifecycle = adapter_lifecycle
        adapter_actions.append(adapter)
        if adapter_lifecycle:
            configure_adapter = RegisterEventHandler(OnProcessStart(
                target_action=adapter,
                on_start=[TimerAction(period=0.5, actions=[EmitEvent(
                    event=ChangeState(
                        lifecycle_node_matcher=matches_action(adapter),
                        transition_id=Transition.TRANSITION_CONFIGURE,
                    ), condition=IfCondition(autostart),
                )])],
            ))
            activate_adapter = RegisterEventHandler(OnStateTransition(
                target_lifecycle_node=adapter, start_state="configuring", goal_state="inactive",
                entities=[EmitEvent(
                    event=ChangeState(
                        lifecycle_node_matcher=matches_action(adapter),
                        transition_id=Transition.TRANSITION_ACTIVATE,
                    ), condition=IfCondition(autostart),
                )],
            ))
            adapter_actions.extend([configure_adapter, activate_adapter])
    else:
        stream_provider = algorithm
        stream_lifecycle = algorithm_spec.get("lifecycle", False)

    slam_parameters = {
        "use_sim_time": use_sim_time,
        "mode": "mapping",
        "plugins.global_map.params.map_frame": profile.frames["map"],
        "plugins.source.params.provider_namespace": namespace.strip("/"),
        **{f"plugins.source.params.{name}": value for name, value in
           _frame_parameters(provider_spec.get("source", {}), profile).items()},
        "plugin_deadline_ms": _typed(LaunchConfiguration("plugin_deadline_ms"), "int"),
        "loop_max_fitness": _typed(LaunchConfiguration("loop_max_fitness"), "float"),
        "loop_min_overlap": _typed(LaunchConfiguration("loop_min_overlap"), "float"),
        "session.output_dir": LaunchConfiguration("output_dir"),
        **{f"frames.{role}": frame for role, frame in profile.frames.items()},
    }
    slam = LifecycleNode(
        package="slam_node", executable="slam_node", name="slam_node", namespace="",
        parameters=[str(share / "config" / "slam_provider_mapping.yaml"), slam_parameters],
        output="screen",
    )
    configure_slam_event = TimerAction(period=0.5, actions=[EmitEvent(
        event=ChangeState(
            lifecycle_node_matcher=matches_action(slam),
            transition_id=Transition.TRANSITION_CONFIGURE,
        ), condition=IfCondition(autostart),
    )])
    if stream_lifecycle:
        configure_slam = RegisterEventHandler(OnStateTransition(
            target_lifecycle_node=stream_provider,
            start_state="activating", goal_state="active", handle_once=True,
            entities=[configure_slam_event],
        ))
    else:
        configure_slam = RegisterEventHandler(OnProcessStart(
            target_action=stream_provider, on_start=[configure_slam_event]
        ))
    activate_slam = RegisterEventHandler(OnStateTransition(
        target_lifecycle_node=slam, start_state="configuring", goal_state="inactive",
        entities=[EmitEvent(
            event=ChangeState(
                lifecycle_node_matcher=matches_action(slam),
                transition_id=Transition.TRANSITION_ACTIVATE,
            ), condition=IfCondition(autostart),
        )],
    ))
    shutdown_after_cleanup = RegisterEventHandler(OnStateTransition(
        target_lifecycle_node=slam, start_state="cleaningup", goal_state="unconfigured", handle_once=True,
        entities=[EmitEvent(event=ShutdownEvent(reason="cleanup requested"))]),
        condition=IfCondition(LaunchConfiguration("shutdown_on_cleanup")),
    )
    bag = ExecuteProcess(
        cmd=["ros2", "bag", "play", LaunchConfiguration("bag_path"), "--clock"],
        name="mapping_bag_play", output="screen",
        condition=IfCondition(PythonExpression(["'", LaunchConfiguration("bag_path"), "' != ''"])),
    )
    start_bag = RegisterEventHandler(OnStateTransition(
        target_lifecycle_node=slam, start_state="activating", goal_state="active",
        entities=[bag], handle_once=True,
    ))
    return [
        profile_node, *auxiliary_nodes, algorithm, *adapter_actions, slam,
        configure_slam, activate_slam, shutdown_after_cleanup, start_bag,
    ]


def generate_launch_description():
    share = _share()
    declarations = [
        DeclareLaunchArgument("provider_manifest", default_value=str(share / "config/providers/fastlio2.yaml")),
        DeclareLaunchArgument("robot_profile", default_value=str(share / "config/robots/differential.yaml")),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("bag_path", default_value=""),
        DeclareLaunchArgument("output_dir", default_value=str(Path.home() / "zkyd_mola_ws/artifacts/mapping")),
        DeclareLaunchArgument("autostart", default_value="true"),
        DeclareLaunchArgument("lidar_topic", default_value="/livox/lidar"),
        DeclareLaunchArgument("imu_topic", default_value="/livox/imu"),
        DeclareLaunchArgument("lidar_type", default_value="1"),
        DeclareLaunchArgument("ordered_lidar_topic", default_value="/zkyd_mola/lidar_ordered"),
        DeclareLaunchArgument("lidar_reorder_window_ms", default_value="0.0"),
        DeclareLaunchArgument("lidar_ordering_queue_depth", default_value="100"),
        DeclareLaunchArgument("publish_sensor_static_tf", default_value="true"),
        DeclareLaunchArgument("loop_max_fitness", default_value="0.35"),
        DeclareLaunchArgument("loop_min_overlap", default_value="0.30"),
        DeclareLaunchArgument("plugin_deadline_ms", default_value="1000"),
        DeclareLaunchArgument("shutdown_on_cleanup", default_value="false"),
    ]
    return LaunchDescription(declarations + [OpaqueFunction(function=_provider_actions)])
