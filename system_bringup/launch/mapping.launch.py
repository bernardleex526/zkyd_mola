from pathlib import Path

from ament_index_python.packages import PackageNotFoundError
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import EmitEvent
from launch.actions import ExecuteProcess
from launch.actions import RegisterEventHandler
from launch.actions import TimerAction
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessStart
from launch.events import matches_action
from launch.substitutions import LaunchConfiguration
from launch.substitutions import PythonExpression
from launch_ros.actions import LifecycleNode
from launch_ros.actions import Node
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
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


def generate_launch_description() -> LaunchDescription:
    share = _package_share()
    use_sim_time = LaunchConfiguration("use_sim_time")
    bag_path = LaunchConfiguration("bag_path")
    output_dir = LaunchConfiguration("output_dir")
    autostart = LaunchConfiguration("autostart")
    rviz = LaunchConfiguration("rviz")

    arguments = [
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("bag_path", default_value=""),
        DeclareLaunchArgument(
            "output_dir",
            default_value=str(Path.home() / "zkyd_mola_ws" / "artifacts" / "mapping"),
        ),
        DeclareLaunchArgument("autostart", default_value="true"),
        DeclareLaunchArgument("rviz", default_value="true"),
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
            str(share / "config" / "fastlio2_mid360.yaml"),
            {"use_sim_time": use_sim_time},
        ],
        output="screen",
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
                "session.output_dir": output_dir,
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
            _static_transform("base_to_lidar_static_tf", "lidar_link", "lidar"),
            _static_transform("base_to_imu_static_tf", "imu_link", "imu"),
            fastlio,
            slam,
            configure_after_start,
            activate_when_inactive,
            start_bag_when_active,
            rviz_node,
        ]
    )
