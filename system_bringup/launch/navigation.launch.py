from pathlib import Path
import tempfile
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnShutdown
from robot_profile.profile import load_profile
from robot_profile.navigation import navigation_parameters
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import SetRemap


def _actions(context):
    share = Path(get_package_share_directory("system_bringup"))
    nav2_share = Path(get_package_share_directory("nav2_bringup"))
    profile = load_profile(LaunchConfiguration("robot_profile").perform(context))
    selected = LaunchConfiguration("nav2_params").perform(context)
    if not selected:
        name = "nav2_smac_rpp.yaml" if profile.kinematics["type"] == "ackermann" else "nav2_navfn_dwb.yaml"
        selected = str(share / "config" / name)
    config = navigation_parameters(profile, yaml.safe_load(Path(selected).read_text()))
    with tempfile.NamedTemporaryFile(mode="w", suffix=".yaml", prefix="zkyd-nav2-", delete=False) as stream:
        yaml.safe_dump(config, stream)
        generated = Path(stream.name)

    def cleanup(context):
        del context
        generated.unlink(missing_ok=True)
        return []

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(nav2_share / "launch/navigation_launch.py")),
        launch_arguments={
            "use_sim_time": LaunchConfiguration("use_sim_time"),
            "autostart": LaunchConfiguration("autostart"),
            "params_file": str(generated),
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
    return [guarded_navigation, RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)]))]


def generate_launch_description():
    share = Path(get_package_share_directory("system_bringup"))
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("autostart", default_value="true"),
        DeclareLaunchArgument("robot_profile", default_value=str(share / "config/robots/differential.yaml")),
        DeclareLaunchArgument("nav2_params", default_value=""),
        OpaqueFunction(function=_actions),
    ])
