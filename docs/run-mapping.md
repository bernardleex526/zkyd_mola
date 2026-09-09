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


## 机器人外参与点云坐标

Robot Profile 中每个传感器的 `extrinsics` 为父坐标系到该传感器的
`[x, y, z, roll, pitch, yaw]`，角度单位为弧度；支持 lidar 挂在 IMU 下的嵌套配置。
Provider manifest 的 `transform_bindings` 用 frame role 指定 parent/child，
可输出 `pose`（xyz + qxyzw）、`translation` 或行优先 `rotation_matrix`。
FAST-LIO 默认绑定 IMU←lidar 到 `mapping.extrinsic_T/R`，并关闭在线外参估计。

FAST-LIO 的 body 里程计和 body 点云指 IMU 坐标系。适配器用
`input.t_base_body`（旧 source 插件为 `t_base_body`）转换机器人基座位姿、
速度及协方差；source 的 `t_base_cloud` 表示 base←输入点云。
SLAM host 在进入子图、回环和地图模块前将点云统一转换到 base，并更新 frame 标识。
VoxelGlobalMap 对已处于 base 的点云不再应用自身外参；直接调用该插件处理传感器
坐标点云时，仍可使用其 `t_base_cloud` 参数。

旧 `mapping.launch.py` 的 `imu_x/y/z/roll/pitch/yaw` 和
`lidar_x/y/z/roll/pitch/yaw` 都相对 base；这些参数同时配置静态 TF、
FAST-LIO 标定与 source 转换。实际使用时应填入经确认的机器人标定值。
非零外参单元与 ROS 节点测试验证坐标一致性，不代表真实数据集精度已经验收。
