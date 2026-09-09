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


def test_standalone_localization_declares_navigation_config():
    import importlib.util
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument
    from launch.substitutions import LaunchConfiguration
    spec = importlib.util.spec_from_file_location("localization_launch", ROOT / "launch/localization.launch.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    context = LaunchContext()
    context.launch_configurations.update(map_yaml="/map.yaml", map_archive="/archive")
    for action in module.generate_launch_description().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    assert LaunchConfiguration("nav2_params").perform(context) == ""


def test_provider_file_custom_model_survives_default_profile_binding(tmp_path, monkeypatch):
    import importlib.util
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument
    from robot_profile.profile import load_profile
    spec = importlib.util.spec_from_file_location("localization_model_launch", ROOT / "launch/localization.launch.py")
    module = importlib.util.module_from_spec(spec); spec.loader.exec_module(module)
    custom = tmp_path / "amcl.yaml"
    custom.write_text(yaml.safe_dump({"amcl": {"ros__parameters": {
        "robot_model_type": "vendor/CustomModel", "min_particles": 80, "max_particles": 160}}}))
    provider = yaml.safe_load(_text("config/providers/amcl.yaml"))["provider"]
    provider["algorithm"]["parameter_files"] = [str(custom)]
    profile = load_profile(ROOT / "config/robots/differential.yaml")
    monkeypatch.setattr(module, "_load", lambda *args: (profile, provider))
    parameters = []
    lifecycle_node = module.LifecycleNode
    def capture(**kwargs):
        if kwargs.get("name") == "amcl": parameters.extend(kwargs["parameters"])
        return lifecycle_node(**kwargs)
    monkeypatch.setattr(module, "LifecycleNode", capture)
    context = LaunchContext()
    context.launch_configurations.update(map_yaml="/map.yaml", map_archive="/archive")
    for action in module.generate_launch_description().entities:
        if isinstance(action, DeclareLaunchArgument): action.execute(context)
    module._actions(context)
    effective = {}
    for layer in parameters:
        if isinstance(layer, dict): effective.update(layer)
        else: effective.update(yaml.safe_load(Path(layer).read_text())["amcl"]["ros__parameters"])
    assert effective["robot_model_type"] == "vendor/CustomModel"
    assert effective["min_particles"] == 80 and effective["max_particles"] == 160
