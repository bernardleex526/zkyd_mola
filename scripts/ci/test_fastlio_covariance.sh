#!/usr/bin/env bash
set -euo pipefail
repo_root=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd -P)
fixture=$(mktemp -d)
trap 'rm -rf -- "$fixture"' EXIT
revision=2fffc570a25d0df172720bac034fbdb6a13d2162
if [[ -n "${ZKYD_FASTLIO_SOURCE:-}" ]]; then
  git clone --quiet --shared --no-checkout "$ZKYD_FASTLIO_SOURCE" "$fixture/vendor"
else
  git init --quiet "$fixture/vendor"
  git -C "$fixture/vendor" remote add origin https://github.com/Ericsii/FAST_LIO_ROS2.git
  git -C "$fixture/vendor" fetch --quiet --depth 1 origin "$revision"
fi
git -C "$fixture/vendor" checkout --quiet --detach "$revision"
python3 "$repo_root/scripts/verify_vendor_patches.py" "$fixture/vendor" "$revision" \
  "$repo_root/third_party/patches/FAST_LIO_ROS2-lidar-timestamp-jitter.patch" \
  "$repo_root/third_party/patches/FAST_LIO_ROS2-odometry-covariance.patch"
c++ -std=c++17 -I/usr/include/eigen3 -I"$fixture/vendor/include" \
  "$repo_root/system_tests/vendor/test_fastlio_covariance.cpp" -o "$fixture/test_covariance"
"$fixture/test_covariance"
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q \
  "$repo_root/system_tests/vendor/test_patch_verifier.py"
