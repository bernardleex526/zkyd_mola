from dataclasses import replace
from pathlib import Path
import yaml
import pytest

from robot_profile.profile import load_profile, ProfileError
from robot_profile.navigation import navigation_parameters, supervisor_parameters

ROOT = Path(__file__).resolve().parents[3] / "system_bringup" / "config"


def test_custom_robot_frames_footprint_and_limits_reach_all_consumers():
    robot = load_profile(ROOT / "robots/differential.yaml")
    robot = replace(robot, frames={**robot.frames, "map": "world", "odom": "wheel", "base": "body"},
                    footprint={"type": "polygon", "points": [[0.5, 0.3], [0.5, -0.3], [-0.5, 0.0]]},
                    limits={**robot.limits, "max_linear_velocity": 0.2})
    original = yaml.safe_load((ROOT / "nav2_navfn_dwb.yaml").read_text())
    result = navigation_parameters(robot, original)
    for name, frame in [("global_costmap", "world"), ("local_costmap", "wheel")]:
        costmap = result[name][name]["ros__parameters"]
        assert costmap["global_frame"] == frame
        assert costmap["robot_base_frame"] == "body"
        assert "robot_radius" not in costmap
        assert yaml.safe_load(costmap["footprint"]) == robot.footprint["points"]
    controller = result["controller_server"]["ros__parameters"]["FollowPath"]
    assert controller["max_vel_x"] == controller["max_speed_xy"] == 0.2
    assert controller["decel_lim_x"] < 0
    assert result["velocity_smoother"]["ros__parameters"]["max_velocity"][0] == 0.2
    assert supervisor_parameters(robot)["base_frame"] == "body"
    assert supervisor_parameters(robot)["max_linear_velocity"] == 0.2
    assert original["global_costmap"]["global_costmap"]["ros__parameters"]["global_frame"] == "map"


def test_omni_enables_lateral_motion_and_ackermann_rejects_holonomic_planner():
    source = yaml.safe_load((ROOT / "nav2_navfn_dwb.yaml").read_text())
    omni = navigation_parameters(load_profile(ROOT / "robots/omnidirectional.yaml"), source)
    controller = omni["controller_server"]["ros__parameters"]["FollowPath"]
    assert controller["min_vel_y"] < 0 < controller["max_vel_y"]
    assert controller["vy_samples"] > 1
    with pytest.raises(ProfileError, match="Ackermann"):
        navigation_parameters(load_profile(ROOT / "robots/ackermann.yaml"), source)


def test_custom_algorithm_parameters_survive_profile_binding():
    robot = load_profile(ROOT / "robots/differential.yaml")
    config = {"planner_server": {"ros__parameters": {"planner_plugins": ["Mine"],
              "Mine": {"plugin": "custom/Planner", "custom_threshold": 0.17}}}}
    result = navigation_parameters(robot, config)
    assert result["planner_server"]["ros__parameters"]["Mine"] == config["planner_server"]["ros__parameters"]["Mine"]


def test_omnidirectional_localization_uses_omni_model_and_preserves_custom_model():
    robot = load_profile(ROOT / "robots/omnidirectional.yaml")
    config = yaml.safe_load((ROOT / "nav2_navfn_dwb.yaml").read_text())
    result = navigation_parameters(robot, config)
    assert result["amcl"]["ros__parameters"]["robot_model_type"] == "nav2_amcl::OmniMotionModel"
    config["amcl"]["ros__parameters"]["robot_model_type"] = "vendor/CustomModel"
    assert navigation_parameters(robot, config)["amcl"]["ros__parameters"]["robot_model_type"] == "vendor/CustomModel"


def test_profile_only_binding_does_not_override_provider_localization_tuning():
    robot = load_profile(ROOT / "robots/differential.yaml")
    binding = navigation_parameters(robot, {})["amcl"]["ros__parameters"]
    provider = {"min_particles": 80, "max_particles": 160, "laser_model_type": "beam"}
    result = {**provider, **binding}
    assert result["min_particles"] == 80 and result["max_particles"] == 160
    assert result["laser_model_type"] == "beam"
    assert result["base_frame_id"] == robot.frames["base"]
