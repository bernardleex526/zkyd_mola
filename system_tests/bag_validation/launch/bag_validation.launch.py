from pathlib import Path

from ament_index_python.packages import PackageNotFoundError
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _mapping_launch() -> Path:
    try:
        share = Path(get_package_share_directory("system_bringup"))
    except (PackageNotFoundError, EnvironmentError):
        share = Path(__file__).resolve().parents[3] / "system_bringup"
    return share / "launch" / "mapping.launch.py"


def generate_launch_description() -> LaunchDescription:
    output_dir = LaunchConfiguration("output_dir")
    include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(_mapping_launch())),
        launch_arguments={
            "use_sim_time": "true",
            "bag_path": "",
            "output_dir": output_dir,
            "autostart": "false",
            "rviz": "false",
            "mode": "validation",
            "lidar_topic": "/zkyd_mola/points_timed",
            "imu_topic": "/IMU",
            "lidar_type": "2",
            "lidar_timestamp_unit": "0",
            "ordered_lidar_topic": "/zkyd_mola/lidar_ordered",
            "lidar_reorder_window_ms": "0.0",
            "lidar_ordering_queue_depth": "100",
            "lidar_ordering_enabled": "false",
            "loop_max_fitness": "0.35",
            "loop_min_overlap": "0.30",
            "plugin_deadline_ms": "10000",
            "shutdown_on_cleanup": "true",
        }.items(),
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "output_dir",
                default_value=(
                    "/home/bernardx526/zkyd_mola_ws/artifacts/" "mid360-office-loop"
                ),
            ),
            DeclareLaunchArgument("time_field", default_value="timestamp"),
            DeclareLaunchArgument("time_unit", default_value="s"),
            DeclareLaunchArgument("time_reference", default_value="absolute"),
            Node(package="sensor_bridge", executable="pointcloud_normalizer",
                 name="pointcloud_normalizer", output="screen", parameters=[{
                     "use_sim_time": True,
                     "input_topic": "/LIDAR/POINTS",
                     "output_topic": "/zkyd_mola/points_timed",
                     "time_field": LaunchConfiguration("time_field"),
                     "time_unit": LaunchConfiguration("time_unit"),
                     "time_reference": LaunchConfiguration("time_reference"),
                 }]),
            include,
        ]
    )
