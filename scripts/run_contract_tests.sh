#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# Each ament_python package intentionally keeps its tests in a top-level
# `test` package. Running those directories in one pytest process makes Python
# resolve different files to the same module name (for example
# `test.test_colcon_unittest`) and raises ImportMismatchError. Keep the test
# processes isolated, matching the CI workflow.
python3 -m pytest -q "$ROOT/slam_ros/sensor_bridge/test"
python3 -m pytest -q "$ROOT/slam_ros/robot_profile/test"
python3 -m pytest -q "$ROOT/slam_ros/localization_provider/test"
python3 -m pytest -q "$ROOT/slam_ros/system_supervisor/test"
python3 -m pytest -q "$ROOT/slam_ros/provider_compat/test"
python3 -m pytest -q \
  "$ROOT/system_bringup/test/test_four_layer_launch.py" \
  "$ROOT/system_tests/gates"

python3 -m py_compile \
  "$ROOT"/slam_ros/robot_profile/robot_profile/*.py \
  "$ROOT"/slam_ros/localization_provider/localization_provider/*.py \
  "$ROOT"/slam_ros/system_supervisor/system_supervisor/*.py \
  "$ROOT"/slam_ros/provider_compat/provider_compat/*.py \
  "$ROOT"/system_bringup/launch/*.py
ros2 run robot_profile validate_system_profile "$ROOT/system_bringup/config/robots/differential.yaml" "$ROOT/system_bringup/config/providers/fastlio2.yaml" --mode mapping
ros2 run robot_profile validate_system_profile "$ROOT/system_bringup/config/robots/differential.yaml" "$ROOT/system_bringup/config/providers/amcl.yaml" --mode localization
