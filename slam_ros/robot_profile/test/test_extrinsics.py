from copy import deepcopy
from dataclasses import replace
from pathlib import Path
import math
import pytest
from robot_profile.profile import load_profile, ProfileError
from robot_profile.extrinsics import transform_between, extrinsic_parameters

ROOT=Path(__file__).resolve().parents[3]

def robot():
    profile=load_profile(ROOT/"system_bringup/config/robots/differential.yaml")
    sensors=deepcopy(profile.sensors)
    sensors["imu"]["extrinsics"]=[1.,0.,0.,0.,0.,math.pi/2]
    sensors["lidar"]["parent_frame"]=profile.frames["imu"]
    sensors["lidar"]["extrinsics"]=[.2,0.,.3,0.,0.,.2]
    return replace(profile,sensors=sensors)

def test_nested_calibration_is_composed_in_correct_direction():
    profile=robot()
    assert transform_between(profile,"imu","lidar")[:3] == pytest.approx([.2,0,.3])
    assert transform_between(profile,"base","lidar")[:3] == pytest.approx([1.,.2,.3])
    assert transform_between(profile,"base","imu")[3:] == pytest.approx([0,0,math.sin(math.pi/4),math.cos(math.pi/4)])

def test_manifest_calibration_formats_are_algorithm_independent():
    result=extrinsic_parameters({"transform_bindings": {
        "offset": {"parent":"imu","child":"lidar","format":"translation"},
        "rotation": {"parent":"imu","child":"lidar","format":"rotation_matrix"},
        "body": {"parent":"base","child":"imu","format":"pose"}}},robot())
    assert result["offset"] == pytest.approx([.2,0,.3])
    assert result["rotation"][:3] == pytest.approx([math.cos(.2),-math.sin(.2),0])
    assert result["body"][0] == 1.0 and len(result["body"])==7

def test_cycles_and_disconnected_sensor_frames_fail_before_launch():
    profile=robot()
    profile.sensors["imu"]["parent_frame"]=profile.frames["lidar"]
    with pytest.raises(ProfileError,match="cycle"):
        transform_between(profile,"base","imu")
    profile.sensors["imu"]["parent_frame"]="missing_mount"
    with pytest.raises(ProfileError,match="disconnected"):
        transform_between(profile,"base","lidar")


def test_identity_sensor_cannot_reparent_robot_base():
    profile = robot()
    profile.sensors["imu"].update(frame=profile.frames["base"],
                                   parent_frame="unknown_mount", extrinsics=[0.] * 6)
    with pytest.raises(ProfileError, match="give base a parent"):
        transform_between(profile, "base", "imu")
