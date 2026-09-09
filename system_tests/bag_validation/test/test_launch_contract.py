import importlib.util
from pathlib import Path

from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription


SOURCE_ROOT = Path(__file__).resolve().parents[3]


def load_validation_launch():
    launch_path = (
        SOURCE_ROOT
        / "system_tests"
        / "bag_validation"
        / "launch"
        / "bag_validation.launch.py"
    )
    spec = importlib.util.spec_from_file_location("bag_validation_launch", launch_path)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_validation_launch_reuses_mapping_stack_with_bag_specific_overrides():
    description = load_validation_launch().generate_launch_description()
    arguments = {
        entity.name
        for entity in description.entities
        if isinstance(entity, DeclareLaunchArgument)
    }
    assert arguments == {"output_dir", "time_field", "time_unit", "time_reference"}

    includes = [
        entity
        for entity in description.entities
        if isinstance(entity, IncludeLaunchDescription)
    ]
    assert len(includes) == 1
    launch_arguments = dict(includes[0].launch_arguments)
    assert set(launch_arguments) == {
        "use_sim_time",
        "bag_path",
        "output_dir",
        "autostart",
        "rviz",
        "mode",
        "lidar_topic",
        "imu_topic",
        "lidar_type",
        "lidar_timestamp_unit",
        "ordered_lidar_topic",
        "lidar_reorder_window_ms",
        "lidar_ordering_queue_depth",
        "lidar_ordering_enabled",
        "loop_max_fitness",
        "loop_min_overlap",
        "plugin_deadline_ms",
        "shutdown_on_cleanup",
    }

    assert launch_arguments["lidar_type"] == "2"
    assert launch_arguments["lidar_timestamp_unit"] == "0"
    assert launch_arguments["lidar_topic"] == "/zkyd_mola/points_timed"
