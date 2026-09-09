"""Bind robot geometry and motion limits without owning Nav2 algorithms."""
from copy import deepcopy
import json

from .profile import ProfileError, RobotProfile


def supervisor_parameters(profile: RobotProfile) -> dict:
    return {
        "map_frame": profile.frames["map"],
        "base_frame": profile.frames["base"],
        "max_linear_velocity": profile.limits["max_linear_velocity"],
        "max_angular_velocity": profile.limits["max_angular_velocity"],
        "kinematics": profile.kinematics["type"],
        "minimum_turning_radius": profile.kinematics.get("minimum_turning_radius", 0.0),
    }


def navigation_parameters(profile: RobotProfile, config: dict) -> dict:
    result = deepcopy(config)
    frames, limits = profile.frames, profile.limits
    kind = profile.kinematics["type"]
    omni = kind == "omnidirectional"
    velocity = limits["max_linear_velocity"]
    angular = limits["max_angular_velocity"]
    accel = limits["max_linear_acceleration"]
    angular_accel = limits["max_angular_acceleration"]

    def params(node):
        return result.setdefault(node, {}).setdefault("ros__parameters", {})

    lidar = profile.sensors.get("lidar", {})
    scan_topic = (lidar.get("topic", "/scan") if lidar.get("type") == "lidar_2d"
                  else lidar.get("navigation_topic", "/scan"))
    params("amcl").update(global_frame_id=frames["map"], odom_frame_id=frames["odom"],
                           base_frame_id=frames["base"], scan_topic=scan_topic)
    amcl = params("amcl")
    if amcl.get("robot_model_type", "") in ("", "nav2_amcl::DifferentialMotionModel", "nav2_amcl::OmniMotionModel"):
        amcl["robot_model_type"] = "nav2_amcl::OmniMotionModel" if omni else "nav2_amcl::DifferentialMotionModel"
    params("map_server")["frame_id"] = frames["map"]
    params("bt_navigator").update(global_frame=frames["map"], robot_base_frame=frames["base"])
    params("behavior_server").update(global_frame=frames["odom"], robot_base_frame=frames["base"])
    for name, frame in [("local_costmap", frames["odom"]), ("global_costmap", frames["map"])]:
        costmap = result.setdefault(name, {}).setdefault(name, {}).setdefault("ros__parameters", {})
        costmap.update(global_frame=frame, robot_base_frame=frames["base"])
        if profile.footprint["type"] == "circle":
            costmap.pop("footprint", None)
            costmap["robot_radius"] = profile.footprint["radius"]
        else:
            costmap.pop("robot_radius", None)
            costmap["footprint"] = json.dumps(profile.footprint["points"])
        for layer in costmap.get("plugins", []):
            observation = costmap.get(layer, {}).get("scan")
            if isinstance(observation, dict):
                observation["topic"] = scan_topic

    planner = params("planner_server")
    for name in planner.get("planner_plugins", []):
        item = planner[name]
        if kind == "ackermann" and "NavfnPlanner" in item.get("plugin", ""):
            raise ProfileError("Ackermann requires a curvature-aware planner; select Smac Hybrid or a compatible custom plugin")
        if "SmacPlannerHybrid" in item.get("plugin", "") and kind == "ackermann":
            item["minimum_turning_radius"] = profile.kinematics["minimum_turning_radius"]

    controller = params("controller_server")
    for name in controller.get("controller_plugins", []):
        item = controller[name]
        if "DWBLocalPlanner" in item.get("plugin", ""):
            item.update(max_vel_x=velocity, min_vel_y=-velocity if omni else 0.0,
                        max_vel_y=velocity if omni else 0.0, max_speed_xy=velocity,
                        max_vel_theta=angular, acc_lim_x=accel, acc_lim_y=accel if omni else 0.0,
                        acc_lim_theta=angular_accel, decel_lim_x=-accel,
                        decel_lim_y=-accel if omni else 0.0, decel_lim_theta=-angular_accel,
                        vy_samples=20 if omni else 1)
        elif "RegulatedPurePursuitController" in item.get("plugin", ""):
            item["desired_linear_vel"] = velocity
            if kind == "ackermann":
                item["use_rotate_to_heading"] = False
                item["regulated_linear_scaling_min_radius"] = profile.kinematics["minimum_turning_radius"]
    params("velocity_smoother").update(
        max_velocity=[velocity, velocity if omni else 0.0, angular],
        min_velocity=[-velocity, -velocity if omni else 0.0, -angular],
        max_accel=[accel, accel if omni else 0.0, angular_accel],
        max_decel=[-accel, -accel if omni else 0.0, -angular_accel])
    return result
