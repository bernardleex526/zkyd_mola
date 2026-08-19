from pathlib import Path

import yaml


ROOT = Path(__file__).resolve().parents[1]


def _text(relative: str) -> str:
    return (ROOT / relative).read_text(encoding="utf-8")


def test_provider_manifests_are_profile_frame_driven():
    amcl = yaml.safe_load(_text("config/providers/amcl.yaml"))["provider"]
    assert amcl["algorithm"]["frame_bindings"] == {
        "global_frame_id": "map",
        "odom_frame_id": "odom",
        "base_frame_id": "base",
    }
    assert amcl["adapter"]["frame_bindings"] == {
        "map_frame": "map",
        "odom_frame": "odom",
        "base_frame": "base",
    }

    fastlio = yaml.safe_load(_text("config/providers/fastlio2.yaml"))["provider"]
    assert fastlio["adapter"]["frame_bindings"] == {
        "output.odom_frame": "odom",
        "output.base_frame": "base",
        "output.cloud_frame": "lidar",
    }
    auxiliary = fastlio["auxiliary_nodes"]
    assert any(item["executable"] == "lidar_ordering_node" for item in auxiliary)


def test_localization_bootstrap_is_fail_closed_and_not_cli_driven():
    launch_source = _text("launch/localization.launch.py")
    bootstrap_source = (ROOT.parent / "slam_ros/localization_provider/localization_provider/bootstrap.py").read_text(
        encoding="utf-8"
    )
    assert 'executable="localization_bootstrap"' in launch_source
    assert "ExecuteProcess" not in launch_source
    assert "ros2 service call" not in launch_source
    assert "load_map rejected" in bootstrap_source
    assert "set_initial_pose rejected" in bootstrap_source
    assert "TRANSITION_ACTIVATE" in bootstrap_source
    assert bootstrap_source.index("load_client") < bootstrap_source.index("pose_client") < bootstrap_source.index("state_client")


def test_navigation_keeps_nav2_behind_supervisor_velocity_gate():
    source = _text("launch/navigation.launch.py")
    assert 'SetRemap(src="/cmd_vel", dst="/cmd_vel_nav")' in source
    assert 'SetRemap(src="cmd_vel_smoothed", dst="/cmd_vel_nav")' in source


def test_autonomy_composes_all_four_layers():
    source = _text("launch/autonomy.launch.py")
    assert 'package="robot_profile"' in source
    assert "localization.launch.py" in source
    assert "navigation.launch.py" in source
    assert 'package="system_supervisor"' in source


def test_mapping_launch_supports_enabled_and_native_provider_paths():
    source = _text("launch/provider_mapping.launch.py")
    assert 'adapter_spec.get("enabled", True)' in source
    assert "stream_provider = algorithm" in source
    assert "stream_lifecycle = algorithm_spec.get" in source
    assert 'package="robot_profile"' in source
    assert 'f"frames.{role}"' in source
