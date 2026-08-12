#!/usr/bin/env bash

set -euo pipefail

repo_root=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd -P)
scratch=$(mktemp -d /tmp/zkyd-mola-dependency-isolation-XXXXXX)
trap 'rm -rf -- "$scratch"' EXIT

if [[ -f /opt/ros/humble/setup.bash ]]; then
  # GTSAM's ROS package also installs a private METIS runtime dependency.
  # shellcheck disable=SC1091
  set +u
  source /opt/ros/humble/setup.bash
  set -u
fi

check_core_commands() {
  local compile_commands=$1
  python3 - "$compile_commands" <<'PY'
import json
import pathlib
import sys

commands_path = pathlib.Path(sys.argv[1])
entries = json.loads(commands_path.read_text(encoding="utf-8"))
core_entries = [
    entry for entry in entries
    if "/slam_core_api/" in entry["file"].replace("\\", "/")
]
if not core_entries:
    raise SystemExit("no slam_core_api compile commands were generated")
forbidden = ("open3d", "gtsam", "pluginlib", "/opt/ros/", "pcl")
for entry in core_entries:
    command = entry.get("command", " ".join(entry.get("arguments", []))).lower()
    matches = [token for token in forbidden if token in command]
    if matches:
        raise SystemExit(
            f"core compile command is polluted by {matches}: {command}"
        )
print(f"core dependency scan passed ({len(core_entries)} compile commands)")
PY
}

build_variant() {
  local name=$1
  local enable_gtsam=$2
  local enable_open3d=$3
  local build_dir="$scratch/$name"

  echo "== dependency-isolation: $name =="
  cmake -S "$repo_root" -B "$build_dir" \
    -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_EXPORT_COMPILE_COMMANDS=ON \
    -DFETCHCONTENT_BASE_DIR="$scratch/fetchcontent" \
    -DZKYD_ENABLE_GTSAM="$enable_gtsam" \
    -DZKYD_ENABLE_OPEN3D="$enable_open3d"
  cmake --build "$build_dir" -j2
  ctest --test-dir "$build_dir" --output-on-failure

  local gtsam_library="$build_dir/slam_plugins/backend_gtsam/libbackend_gtsam.so"
  local open3d_library="$build_dir/slam_plugins/registration_open3d/libregistration_open3d.so"
  if [[ "$enable_gtsam" == ON ]]; then
    test -f "$gtsam_library"
  else
    test ! -e "$gtsam_library"
    echo "SKIP backend_gtsam: ZKYD_ENABLE_GTSAM=OFF"
  fi
  if [[ "$enable_open3d" == ON ]]; then
    test -f "$open3d_library"
  else
    test ! -e "$open3d_library"
    echo "SKIP registration_open3d: ZKYD_ENABLE_OPEN3D=OFF"
  fi
  check_core_commands "$build_dir/compile_commands.json"
}

build_variant without-gtsam OFF ON
build_variant without-open3d ON OFF
build_variant all-enabled ON ON

echo "dependency isolation acceptance passed"
