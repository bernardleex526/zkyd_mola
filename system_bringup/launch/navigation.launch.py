from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import SetRemap


def generate_launch_description():
    share = Path(get_package_share_directory("system_bringup"))
    nav2_share = Path(get_package_share_directory("nav2_bringup"))
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(nav2_share / "launch/navigation_launch.py")),
        launch_arguments={
            "use_sim_time": LaunchConfiguration("use_sim_time"),
            "autostart": LaunchConfiguration("autostart"),
            "params_file": LaunchConfiguration("nav2_params"),
        }.items(),
    )
    # Safety invariant: Nav2 never owns /cmd_vel. Its output is private to the
    # supervisor, which is the only process allowed to publish robot /cmd_vel.
    guarded_navigation = GroupAction(actions=[
        SetRemap(src="/cmd_vel", dst="/cmd_vel_nav"),
        # Humble's navigation_launch.py explicitly remaps the velocity smoother
        # output from cmd_vel_smoothed back to cmd_vel. Add an earlier exact
        # source rule so that final output remains behind the supervisor gate.
        SetRemap(src="cmd_vel_smoothed", dst="/cmd_vel_nav"),
        navigation,
    ])
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("autostart", default_value="true"),
        DeclareLaunchArgument("nav2_params", default_value=str(share / "config/nav2_navfn_dwb.yaml")),
        guarded_navigation,
    ])
