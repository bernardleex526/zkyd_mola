from pathlib import Path
import pytest
from robot_profile.profile import ProfileError, load_profile

def write(tmp_path: Path, text: str) -> Path:
    p=tmp_path/"robot.yaml"; p.write_text(text); return p

def valid():
    return """robot:
  id: r1
  namespace: r1
  frames: {map: map, odom: odom, base: base_link, lidar: lidar, imu: imu}
  kinematics: {type: differential}
  footprint: {type: circle, radius: 0.3}
  limits: {max_linear_velocity: 1.0, max_angular_velocity: 1.2, max_linear_acceleration: 0.5, max_angular_acceleration: 1.0}
  sensors: {lidar: {available: true}, imu: {available: true}}
  compute: {cpu_threads: 4, memory_limit_mb: 2048, gpu_available: false}
"""
def test_valid_profile(tmp_path):
    p=load_profile(write(tmp_path,valid())); assert "sensor:lidar" in p.capabilities(); assert p.robot_id=="r1"
def test_invalid_frames_fail(tmp_path):
    with pytest.raises(ProfileError): load_profile(write(tmp_path,valid().replace("odom: odom", "odom: map")))
