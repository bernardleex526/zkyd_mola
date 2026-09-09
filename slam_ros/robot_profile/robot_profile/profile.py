from __future__ import annotations

from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any
import json
import math

import yaml


class ProfileError(ValueError):
    """Raised when a robot profile violates the stable profile contract."""


@dataclass(frozen=True)
class RobotProfile:
    robot_id: str
    robot_namespace: str
    frames: dict[str, str]
    kinematics: dict[str, Any]
    footprint: dict[str, Any]
    limits: dict[str, float]
    sensors: dict[str, dict[str, Any]]
    compute: dict[str, Any]

    def capabilities(self) -> set[str]:
        result = {f"kinematics:{self.kinematics['type']}", "compute:cpu"}
        for name, cfg in self.sensors.items():
            if bool(cfg.get("available", False)):
                result.add(f"sensor:{name}")
                sensor_type = str(cfg.get("type", "")).strip()
                if sensor_type:
                    result.add(f"sensor_type:{sensor_type}")
        if bool(self.compute.get("gpu_available", False)):
            result.add("compute:gpu")
        return result

    def normalized_json(self) -> str:
        value = asdict(self)
        value["capabilities"] = sorted(self.capabilities())
        return json.dumps(value, ensure_ascii=False, sort_keys=True, separators=(",", ":"))


def _mapping(value: Any, name: str) -> dict[str, Any]:
    if not isinstance(value, dict):
        raise ProfileError(f"{name} must be a mapping")
    return value


def _positive_number(value: Any, name: str, allow_zero: bool = False) -> float:
    if not isinstance(value, (int, float)) or isinstance(value, bool):
        raise ProfileError(f"{name} must be numeric")
    result = float(value)
    if not math.isfinite(result):
        raise ProfileError(f"{name} must be finite")
    invalid = result < 0.0 if allow_zero else result <= 0.0
    if invalid:
        raise ProfileError(f"{name} must be {'non-negative' if allow_zero else 'positive'}")
    return result


def _frame(value: Any, name: str) -> str:
    result = str(value or "").strip().strip("/")
    if not result or result.startswith("/") or "//" in result:
        raise ProfileError(f"{name} must be a canonical relative frame name")
    return result


def load_profile(path: str | Path) -> RobotProfile:
    source = Path(path).expanduser().resolve()
    if not source.is_file():
        raise ProfileError(f"profile does not exist: {source}")
    raw = yaml.safe_load(source.read_text(encoding="utf-8"))
    root = _mapping(raw, "profile")
    robot = _mapping(root.get("robot"), "robot")

    robot_id = str(robot.get("id", "")).strip()
    if not robot_id:
        raise ProfileError("robot.id must not be empty")
    namespace = str(robot.get("namespace", "")).strip().strip("/")

    raw_frames = _mapping(robot.get("frames"), "robot.frames")
    required_frames = {"map", "odom", "base", "lidar", "imu"}
    if not required_frames.issubset(raw_frames):
        raise ProfileError("robot.frames must define map, odom, base, lidar and imu")
    frames = {name: _frame(raw_frames[name], f"robot.frames.{name}") for name in required_frames}
    if len({frames["map"], frames["odom"], frames["base"]}) != 3:
        raise ProfileError("map, odom and base frames must be distinct")

    kinematics = _mapping(robot.get("kinematics"), "robot.kinematics").copy()
    kind = str(kinematics.get("type", "")).strip()
    if kind not in {"differential", "omnidirectional", "ackermann", "legged", "tracked"}:
        raise ProfileError("unsupported robot.kinematics.type")
    kinematics["type"] = kind
    if kind == "ackermann":
        kinematics["minimum_turning_radius"] = _positive_number(
            kinematics.get("minimum_turning_radius"), "robot.kinematics.minimum_turning_radius"
        )

    footprint = _mapping(robot.get("footprint"), "robot.footprint").copy()
    footprint_type = str(footprint.get("type", "")).strip()
    if footprint_type == "circle":
        footprint["radius"] = _positive_number(footprint.get("radius"), "robot.footprint.radius")
    elif footprint_type == "polygon":
        points = footprint.get("points")
        if not isinstance(points, list) or len(points) < 3:
            raise ProfileError("polygon footprint requires at least three [x,y] points")
        normalized_points = []
        for index, point in enumerate(points):
            if not isinstance(point, list) or len(point) != 2:
                raise ProfileError("polygon footprint requires [x,y] points")
            normalized_points.append([
                _positive_number(abs(point[0]), f"footprint.points[{index}].x", allow_zero=True) * (-1 if point[0] < 0 else 1),
                _positive_number(abs(point[1]), f"footprint.points[{index}].y", allow_zero=True) * (-1 if point[1] < 0 else 1),
            ])
        footprint["points"] = normalized_points
    else:
        raise ProfileError("robot.footprint.type must be circle or polygon")

    limits_raw = _mapping(robot.get("limits"), "robot.limits")
    limits = {
        name: _positive_number(limits_raw.get(name), f"robot.limits.{name}")
        for name in (
            "max_linear_velocity",
            "max_angular_velocity",
            "max_linear_acceleration",
            "max_angular_acceleration",
        )
    }

    sensors_raw = _mapping(robot.get("sensors"), "robot.sensors")
    sensors = {str(name): _mapping(cfg, f"robot.sensors.{name}").copy() for name, cfg in sensors_raw.items()}
    if not sensors or not any(bool(cfg.get("available", False)) for cfg in sensors.values()):
        raise ProfileError("at least one sensor must be available")
    for name, sensor in sensors.items():
        if "frame" in sensor:
            sensor["frame"] = _frame(sensor["frame"], f"robot.sensors.{name}.frame")
        elif name in frames:
            sensor["frame"] = frames[name]
        if "parent_frame" in sensor:
            sensor["parent_frame"] = _frame(
                sensor["parent_frame"], f"robot.sensors.{name}.parent_frame"
            )
        else:
            sensor["parent_frame"] = frames["base"]
        extrinsics = sensor.get("extrinsics", [0.0] * 6)
        if not isinstance(extrinsics, list) or len(extrinsics) != 6:
            raise ProfileError(
                f"robot.sensors.{name}.extrinsics must be [x,y,z,roll,pitch,yaw]"
            )
        normalized_extrinsics = []
        for index, value in enumerate(extrinsics):
            if not isinstance(value, (int, float)) or isinstance(value, bool):
                raise ProfileError(f"robot.sensors.{name}.extrinsics[{index}] must be numeric")
            value = float(value)
            if not math.isfinite(value):
                raise ProfileError(f"robot.sensors.{name}.extrinsics[{index}] must be finite")
            normalized_extrinsics.append(value)
        sensor["extrinsics"] = normalized_extrinsics

    compute = _mapping(robot.get("compute"), "robot.compute").copy()
    cpu_threads = _positive_number(compute.get("cpu_threads"), "robot.compute.cpu_threads")
    memory_limit_mb = _positive_number(compute.get("memory_limit_mb"), "robot.compute.memory_limit_mb")
    if not cpu_threads.is_integer() or not memory_limit_mb.is_integer():
        raise ProfileError("compute.cpu_threads and compute.memory_limit_mb must be integers")
    compute["cpu_threads"] = int(cpu_threads)
    compute["memory_limit_mb"] = int(memory_limit_mb)
    compute["gpu_available"] = bool(compute.get("gpu_available", False))

    profile = RobotProfile(robot_id, namespace, frames, kinematics, footprint, limits, sensors, compute)
    from .extrinsics import transform_between
    for name, sensor in sensors.items():
        if sensor.get("available", False) and sensor.get("frame"):
            transform_between(profile, "base", name)
    return profile
