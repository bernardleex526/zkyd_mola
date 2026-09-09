from pathlib import Path
import yaml
from robot_profile.navigation import navigation_parameters

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler, TimerAction
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessStart
from launch.events import matches_action
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from launch_ros.parameter_descriptions import ParameterValue
from lifecycle_msgs.msg import Transition
from robot_profile.capability import validate_files


def _share() -> Path:
    try:
        return Path(get_package_share_directory("system_bringup"))
    except PackageNotFoundError:
        return Path(__file__).resolve().parents[1]


def _typed(value, value_type):
    return ParameterValue(value, value_type=value_type)


def _frame_parameters(spec: dict, profile) -> dict:
    result = {}
    for parameter_name, frame_role in spec.get("frame_bindings", {}).items():
        role = str(frame_role)
        if role not in profile.frames:
            raise RuntimeError(f"unknown robot profile frame role: {role}")
        result[str(parameter_name)] = profile.frames[role]
    return result


def _load(path: str, profile_path: str):
    profile, checked = validate_files(profile_path, path, "localization")
    return profile, checked.raw


def _actions(context):
    share = _share()
    manifest_path = LaunchConfiguration("provider_manifest").perform(context)
    profile_path = LaunchConfiguration("robot_profile").perform(context)
    profile, spec = _load(manifest_path, profile_path)
    namespace = "/" + str(spec["namespace"]).strip("/")
    algorithm_spec = spec["algorithm"]
    adapter_spec = spec.get("adapter", {})
    use_sim_time = LaunchConfiguration("use_sim_time")
    autostart = LaunchConfiguration("autostart")

    map_server = LifecycleNode(
        package="nav2_map_server", executable="map_server", name="map_server", namespace="",
        parameters=[{"use_sim_time": use_sim_time, "yaml_filename": LaunchConfiguration("map_yaml"), "frame_id": profile.frames["map"],
                     "topic_name": "/localization/bootstrap_map"}],
        output="screen",
    )
    algorithm_files = []
    for item in algorithm_spec.get("parameter_files", []):
        path = Path(str(item))
        algorithm_files.append(str(path if path.is_absolute() else share / "config" / path))
    selected = LaunchConfiguration("nav2_params").perform(context)
    # Provider parameter_files remain authoritative unless the caller supplies
    # an explicit override; profile binding only contributes robot properties.
    configured = navigation_parameters(profile, yaml.safe_load(Path(selected).read_text()) if selected else {})
    profile_parameters = configured.get(algorithm_spec["name"], {}).get("ros__parameters", {}).copy()
    model_defaults = {}
    if not selected and "robot_model_type" in profile_parameters:
        # Explicit provider models override the profile-derived default; the
        # frame bindings below still remain canonical for every provider.
        model_defaults["robot_model_type"] = profile_parameters.pop("robot_model_type")
    algorithm_parameters = {
        **profile_parameters,
        "use_sim_time": use_sim_time,
        **algorithm_spec.get("parameters", {}),
        **_frame_parameters(algorithm_spec, profile),
    }
    algorithm = LifecycleNode(
        package=algorithm_spec["package"], executable=algorithm_spec["executable"],
        name=algorithm_spec["name"], namespace=algorithm_spec.get("namespace", ""),
        parameters=[model_defaults] + algorithm_files + [algorithm_parameters],
        remappings=[("map", "/localization/bootstrap_map")], output="screen",
    )
    manager = Node(
        package="nav2_lifecycle_manager", executable="lifecycle_manager",
        name="lifecycle_manager_localization",
        parameters=[{
            "use_sim_time": use_sim_time,
            "autostart": autostart,
            "node_names": ["map_server", algorithm_spec["name"]],
            "bond_timeout": 4.0,
        }], output="screen",
    )

    adapter_actions = []
    if adapter_spec.get("enabled", True):
        adapter_parameters = {
            "use_sim_time": use_sim_time,
            **adapter_spec.get("parameters", {}),
            **_frame_parameters(adapter_spec, profile),
        }
        adapter = LifecycleNode(
            package=adapter_spec["package"], executable=adapter_spec["executable"],
            name=adapter_spec["name"], namespace=adapter_spec.get("namespace", ""),
            parameters=[adapter_parameters], output="screen",
        )
        stream_provider = adapter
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
        adapter_actions = [adapter, configure_adapter, activate_adapter]
    else:
        stream_provider = algorithm

    slam_parameters = {
        "use_sim_time": use_sim_time,
        "mode": "localization",
        "plugins.global_map.params.map_frame": profile.frames["map"],
        "plugins.source.params.provider_namespace": namespace.strip("/"),
        **{f"frames.{role}": frame for role, frame in profile.frames.items()},
    }
    slam = LifecycleNode(
        package="slam_node", executable="slam_node", name="slam_node", namespace="",
        parameters=[str(share / "config/slam_provider_localization.yaml"), slam_parameters],
        output="screen",
    )
    configure_event = TimerAction(period=0.5, actions=[EmitEvent(
        event=ChangeState(
            lifecycle_node_matcher=matches_action(slam),
            transition_id=Transition.TRANSITION_CONFIGURE,
        ), condition=IfCondition(autostart),
    )])
    if adapter_spec.get("enabled", True) or algorithm_spec.get("lifecycle", True):
        configure_slam = RegisterEventHandler(OnStateTransition(
            target_lifecycle_node=stream_provider,
            start_state="activating", goal_state="active", handle_once=True,
            entities=[configure_event],
        ))
    else:
        configure_slam = RegisterEventHandler(OnProcessStart(
            target_action=stream_provider, on_start=[configure_event],
        ))

    bootstrap = Node(
        package="localization_provider", executable="localization_bootstrap",
        name="localization_bootstrap", namespace="",
        parameters=[{
            "use_sim_time": use_sim_time,
            "map_archive": LaunchConfiguration("map_archive"),
            "map_frame": profile.frames["map"],
            "initial_x": _typed(LaunchConfiguration("initial_x"), float),
            "initial_y": _typed(LaunchConfiguration("initial_y"), float),
            "initial_yaw": _typed(LaunchConfiguration("initial_yaw"), float),
            "initial_xy_variance": _typed(LaunchConfiguration("initial_xy_variance"), float),
            "initial_yaw_variance": _typed(LaunchConfiguration("initial_yaw_variance"), float),
        }],
        condition=IfCondition(autostart), output="screen",
    )
    prepare = RegisterEventHandler(OnStateTransition(
        target_lifecycle_node=slam, start_state="configuring", goal_state="inactive",
        handle_once=True, entities=[bootstrap],
    ))
    return [map_server, algorithm, manager, *adapter_actions, slam, configure_slam, prepare]


def generate_launch_description():
    share = _share()
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("autostart", default_value="true"),
        DeclareLaunchArgument("nav2_params", default_value=""),
        DeclareLaunchArgument("map_yaml"),
        DeclareLaunchArgument("map_archive"),
        DeclareLaunchArgument("initial_x", default_value="0.0"),
        DeclareLaunchArgument("initial_y", default_value="0.0"),
        DeclareLaunchArgument("initial_yaw", default_value="0.0"),
        DeclareLaunchArgument("initial_xy_variance", default_value="0.25"),
        DeclareLaunchArgument("initial_yaw_variance", default_value="0.0685"),
        DeclareLaunchArgument("robot_profile", default_value=str(share / "config/robots/differential.yaml")),
        DeclareLaunchArgument("provider_manifest", default_value=str(share / "config/providers/amcl.yaml")),
        OpaqueFunction(function=_actions),
    ])
