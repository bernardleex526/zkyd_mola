from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory("system_bringup"))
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
        }.items())
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(share / "launch/navigation.launch.py")),
        launch_arguments={
            "use_sim_time": LaunchConfiguration("use_sim_time"),
            "autostart": LaunchConfiguration("autostart"),
            "nav2_params": LaunchConfiguration("nav2_params"),
        }.items())
    supervisor = Node(package="system_supervisor", executable="system_supervisor", name="system_supervisor",
                      parameters=[str(Path(get_package_share_directory("system_supervisor")) / "config/supervisor.yaml"),
                                  {"use_sim_time": LaunchConfiguration("use_sim_time")}], output="screen")
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("autostart", default_value="true"),
        DeclareLaunchArgument("map_yaml"),
        DeclareLaunchArgument("map_archive"),
        DeclareLaunchArgument("robot_profile", default_value=str(share / "config/robots/differential.yaml")),
        DeclareLaunchArgument("nav2_params", default_value=str(share / "config/nav2_navfn_dwb.yaml")),
        DeclareLaunchArgument("localization_provider_manifest", default_value=str(share / "config/providers/amcl.yaml")),
        profile, localization, navigation, supervisor,
    ])
