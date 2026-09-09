from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from robot_profile.profile import load_profile
from robot_profile.navigation import supervisor_parameters


def _actions(context):
    share = Path(get_package_share_directory("system_bringup"))
    robot = load_profile(LaunchConfiguration("robot_profile").perform(context))
    profile = Node(package="robot_profile", executable="robot_profile_node", name="robot_profile",
                   parameters=[{"profile_path": LaunchConfiguration("robot_profile"),
                                "use_sim_time": LaunchConfiguration("use_sim_time")}], output="screen")
    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(share / "launch/localization.launch.py")),
        launch_arguments={
            "use_sim_time": LaunchConfiguration("use_sim_time"),
            "autostart": LaunchConfiguration("autostart"),
            "map_yaml": LaunchConfiguration("map_yaml"),
            "map_archive": LaunchConfiguration("map_archive"),
            "nav2_params": LaunchConfiguration("nav2_params"),
            "robot_profile": LaunchConfiguration("robot_profile"),
            "provider_manifest": LaunchConfiguration("localization_provider_manifest"),
            **{key: LaunchConfiguration(key) for key in ("initial_x", "initial_y", "initial_yaw")},
        }.items())
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(share / "launch/navigation.launch.py")),
        launch_arguments={
            "use_sim_time": LaunchConfiguration("use_sim_time"),
            "autostart": LaunchConfiguration("autostart"),
            "nav2_params": LaunchConfiguration("nav2_params"),
            "robot_profile": LaunchConfiguration("robot_profile"),
        }.items())
    supervisor = Node(package="system_supervisor", executable="system_supervisor", name="system_supervisor",
                      parameters=[str(Path(get_package_share_directory("system_supervisor")) / "config/supervisor.yaml"),
                                  {**supervisor_parameters(robot), "use_sim_time": LaunchConfiguration("use_sim_time")}], output="screen")
    return [profile, localization, navigation, supervisor]


def generate_launch_description():
    share = Path(get_package_share_directory("system_bringup"))
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("autostart", default_value="true"),
        DeclareLaunchArgument("map_yaml"),
        DeclareLaunchArgument("map_archive"),
        DeclareLaunchArgument("initial_x", default_value="0.0"),
        DeclareLaunchArgument("initial_y", default_value="0.0"),
        DeclareLaunchArgument("initial_yaw", default_value="0.0"),
        DeclareLaunchArgument("robot_profile", default_value=str(share / "config/robots/differential.yaml")),
        DeclareLaunchArgument("nav2_params", default_value=""),
        DeclareLaunchArgument("localization_provider_manifest", default_value=str(share / "config/providers/amcl.yaml")),
        OpaqueFunction(function=_actions),
    ])
