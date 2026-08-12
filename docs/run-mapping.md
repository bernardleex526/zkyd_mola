# FAST-LIO2 + MID360 mapping bringup

This bringup is the Phase C exploration baseline. FAST-LIO2 remains the pinned
external `fast_lio/fastlio_mapping` process. The repository-owned adapter turns
`/Odometry` and `/cloud_registered_body` into modular keyframes. The SLAM node
owns `map -> odom`; the adapter owns `odom -> base_link`.

## Build

Run from a clean ROS 2 Humble shell. The setup command rejects X30/M20 overlay
paths, verifies all vendor SHAs, builds the workspace-local Livox SDK, and
selects the upstream ROS 2 driver manifest without patching tracked vendor
files.

```bash
source /opt/ros/humble/setup.bash
bash /mnt/d/slam/zkyd_mola/scripts/setup_wsl_workspace.sh
source /home/bernardx526/zkyd_mola_ws/vendor_setup.bash
cd /home/bernardx526/zkyd_mola_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --base-paths src \
  --build-base build/phase-c --install-base install/phase-c \
  --log-base log/phase-c-vendor --packages-select livox_ros_driver2 \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DROS_EDITION=ROS2 \
  -DHUMBLE_ROS=humble
source /home/bernardx526/zkyd_mola_ws/install/phase-c/setup.bash
colcon build --base-paths src \
  --build-base build/phase-c --install-base install/phase-c \
  --log-base log/phase-c --packages-up-to system_bringup \
  --cmake-args -DCMAKE_BUILD_TYPE=Release \
  -DAMENT_CMAKE_SYMLINK_INSTALL=OFF
```

Do not switch an existing build directory between copied and symlink installs;
use one layout consistently. The explicit CMake option also clears a stale
symlink-install value from an existing CMake cache. The Phase A-C workspace
uses copied installs.

## Hardware run

The launch file deliberately defaults both `base_link -> lidar_link` and
`base_link -> imu_link` to identity. Those values are placeholders for this
exploration stack, not an X30 or M20 calibration. Supply measured extrinsics
before moving the robot.

```bash
source /opt/ros/humble/setup.bash
source /home/bernardx526/zkyd_mola_ws/vendor_setup.bash
source /home/bernardx526/zkyd_mola_ws/install/phase-c/setup.bash
mkdir -p /home/bernardx526/zkyd_mola_ws/artifacts
ros2 launch system_bringup mapping.launch.py \
  use_sim_time:=false autostart:=true rviz:=true \
  output_dir:=/home/bernardx526/zkyd_mola_ws/artifacts/live-map \
  lidar_x:=0.0 lidar_y:=0.0 lidar_z:=0.0 \
  lidar_roll:=0.0 lidar_pitch:=0.0 lidar_yaw:=0.0
```

The Livox driver is intentionally not started by this launch file when using a
bag. For a live sensor, start the pinned `livox_ros_driver2` driver with the
site-specific MID360 network JSON, then start this mapping launch.

## Bag run

```bash
ros2 launch system_bringup mapping.launch.py \
  use_sim_time:=true autostart:=true rviz:=true \
  bag_path:=/absolute/path/to/bag_directory \
  output_dir:=/home/bernardx526/zkyd_mola_ws/artifacts/bag-map
```

`bag_path` must be an absolute rosbag2 directory or metadata path accepted by
`ros2 bag play`. Upstream FAST-LIO2 PCD saving, path publication, and global-map
publication are disabled; canonical maps come only from `slam_node`.

To persist a revision-consistent map, deactivate first so the engine flushes
and optimizes, then call the repository service with an absolute directory:

```bash
ros2 lifecycle set /slam_node deactivate
ros2 service call /slam/save_map slam_interfaces/srv/SaveMap \
  "{absolute_path: /home/bernardx526/zkyd_mola_ws/artifacts/bag-map}"
```

Algorithm changes use configuration selection plus process restart. Runtime
plugin hot switching is not supported.
