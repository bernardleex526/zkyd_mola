# Phase 0 笔记草稿（Task 1 构建）

> 草稿：Task 4 汇总为正式笔记。构建目标：MOLA 3.1.0（main @ 8675666）源码克隆与 colcon 构建，产物 `mola-cli`。

## 1. 依赖清单

### 系统 apt 包（预装验证通过，`dpkg-query -W`）

| 包 | 版本 |
|---|---|
| libgtsam-dev | 4.2.0-4ubuntu2 |
| libyaml-cpp-dev | 0.7.0+dfsg-8build1 |
| libmrpt-dev（系统，实际未用，见踩坑 #3） | 1:2.4.2+ds-2 |
| libeigen3-dev | 3.4.0-2ubuntu2 |
| libtbb-dev | 2021.5.0-7ubuntu2 |
| libnanoflann-dev | 1.4.2+ds-1（CMake 报告 1.9.0，见踩坑 #6） |
| libglfw3-dev | 3.3.6-1 |
| ros-humble-angles / cv-bridge / geometry-msgs / nav-msgs / pcl-ros / rclcpp / rclpy / rosbag2 / rviz2 / sensor-msgs / std-msgs / std-srvs / tf2 / tf2-eigen / tf2-geometry-msgs / tf2-ros / visualization-msgs | 均预装（2026.06 构建版本） |

### 用户级解包依赖（`apt-get download` + `dpkg -x` 到 `~/aptroot`，无 sudo）

| 包 | 版本 | 用途 |
|---|---|---|
| ros-humble-mrpt-libbase/libmath/libposes/libopengl/libobs/libmaps/libgui/libhwdrivers/libslam/libnav/libtclap/libapps | 2.15.18 | MRPT 2.15.18 运行时库与头文件（MOLA 3.1.0 的官方 humble 构建基线） |
| ros-humble-mrpt-libros-bridge | 3.5.3 | mrpt-ros2bridge（mola_bridge_ros2 需要） |
| ros-humble-mrpt-msgs | 0.6.0 | mrpt_msgs 消息 |
| ros-humble-mrpt-nav-interfaces | 2.5.0 | mrpt_nav_interfaces |
| ros-humble-mrpt-generic-sensor / msgs-bridge / sensorlib | 0.3.0 / 2.5.0 / 0.3.0 | libros-bridge 依赖链 |
| ros-humble-gps-msgs / geographic-msgs | 2.1.2 / 1.0.6 | mola_input_rosbag2 / bridge 需要 |
| libcli11-dev | 2.1.2+ds-1 | mola-cli / mp2p_icp apps 需要（header-only） |

### 源码仓库（`~/mola_ws/src/`，git 克隆，WSL 主目录）

| 仓库 | 提交 | 说明 |
|---|---|---|
| mola | 8675666（3.1.0） | 主仓库；需子模块：mola_metric_maps/3rdparty/robin-map、mola_viz_imgui/3rdparty/{imgui,implot} |
| mola_common | b5c4afc | 必需（CMake 工具函数，mola_pose_list 等 find_package(mola_common)） |
| mp2p_icp | 3d08ef0 | 必需（mp2p_icp_map 库）；需子模块 3rdparty/robin-map |

## 2. 构建命令与耗时

```bash
# 工作区布局（注意：MOLA 3.1.0 拆分为多仓库，须放同一 colcon 工作区）
~/mola_ws/src/{mola, mola_common, mp2p_icp}

# 关键环境变量（MRPT 2.15.18 解包前缀）
export MRPT_ROOT=/home/bernardx526/aptroot/opt/ros/humble
export MRPT_DIR=$MRPT_ROOT/share/mrpt
export CMAKE_PREFIX_PATH=$MRPT_ROOT/lib/cmake:$MRPT_ROOT/share:$CMAKE_PREFIX_PATH
export AMENT_PREFIX_PATH=$MRPT_ROOT:$AMENT_PREFIX_PATH
export LD_LIBRARY_PATH=$MRPT_ROOT/lib:$LD_LIBRARY_PATH

# 构建
source /opt/ros/humble/setup.bash
cd ~/mola_ws
colcon build --cmake-args -DCMAKE_PREFIX_PATH="$MRPT_ROOT/lib/cmake;$MRPT_ROOT/share" \
  --event-handlers console_cohesion+ 2>&1 | tee build.log
```

- 结果：**21/21 包成功**（mola_common、mola_msgs、mola_yaml、mola_demos、mola_pose_list、mola_traj_tools、mola_kernel、mp2p_icp_core、mola_metric_maps、mola、mola_input_lidar_bin_dataset、mola_input_rawlog、mola_input_rosbag2、mola_input_video、mola_relocalization、mola_viz、mola_viz_imgui、mola_bridge_ros2、mola_launcher、mp2p_icp、mp2p_icp_viz），`grep -c '^Failed'` = 0。
- 验证：`mola-cli --help` 输出正常（bin 位于 `install/mola_launcher/bin/mola-cli`，运行时需 `source install/setup.bash` + LD_LIBRARY_PATH 含 aptroot/lib）。
- 耗时：全量构建约 10–25 分钟（含 mp2p_icp_core 大包；本任务最后一次增量重编 21 包仅 73s，多次全量重编因环境问题累计约 1.5h，见踩坑）。

## 3. 构建踩坑记录

1. **git 代理配置错误**：git 全局 `http.proxy=127.0.0.1:7891`（WSL 内不可达，超时 135s）；env 代理 `http://127.0.0.1:7890` 才可用。克隆统一加 `-c http.proxy=http://127.0.0.1:7890`。
2. **子模块缺失**：mp2p_icp（robin-map）与 mola_viz_imgui（imgui/implot）——`git submodule update --init --recursive` 补拉；mola_viz_imgui 缺 imgui 时 CMake 直接 FATAL。
3. **系统 libmrpt-dev 2.4.2 太旧**：MOLA 3.1.0 / mp2p_icp 要求 MRPT ≥ 2.15.4，且用了 MRPT 3.x 才有的 API（`saveToTextFile_TUM`、`nn_multiple_search`）。2.4.2 上 mola_traj_tools 编译失败。**解法**：apt 源中有 ROS humble 官方 MRPT 2.15.18 二进制（MOLA 3.1.0 的官方 humble 构建基线），`apt-get download` + `dpkg -x` 到用户目录，无需 sudo。
4. **MRPT 头文件混装陷阱**：ros 源同时存在两套包——`ros-humble-mrpt-lib*`（2.15.18，连字符库名）与 `ros-humble-mrpt-*`（3.0.4，下划线库名），都写 `include/mrpt/`。全量解包会互相覆盖导致 version.h(2.15.18)+get_env.h(3.0.4) 混装，链接报 `undefined reference to get_env_string_threadsafe`。**解法**：只解包 2.15.18 lib 系列 + ROS 接口包。
5. **CMAKE_PREFIX_PATH 搜索模式坑**：ROS 包的 cmake config 在 `<prefix>/lib/cmake/<name>/`，标准前缀搜索不命中（需 `<prefix>/<name>*` 模式）；MOLA 的 `find_package(MRPT)` 大小写敏感（share/mrpt 不匹配 MRPT*）。**解法**：CMAKE_PREFIX_PATH 同时指向 `$MRPT_ROOT/lib/cmake` 与 `$MRPT_ROOT/share`，并显式 `MRPT_DIR=$MRPT_ROOT/share/mrpt`。
6. **CLI11 符号链接导致 PACKAGE_PREFIX_DIR 错误**：符号链接进 CMAKE_PREFIX_PATH 时 CMake 推导的前缀错误（include 目录指向不存在的 usr/share/include）。**解法**：把 CLI11Config.cmake + CLI.hpp 头文件真实复制到 `$MRPT_ROOT/lib/cmake/CLI11` 与 `$MRPT_ROOT/include/CLI`。
7. **MRPT 2.15.18 头文件自身 bug**：`CVoxelMapOccupancyBase.h:410` 将 `colormap()` 返回的 `TColorf` 赋给 `TColor`（mp2p_icp 实例化时报错）。**解法**：追加 `.asTColor()`（patch 用户级解包头文件，不动系统）。
8. **nanoflann 版本不足（警告非错误）**：`mola_metric_maps` 提示 nanoflann 1.9.0 < 1.10，`mola::IncrementalPointCloud` 以 stub 形式构建（运行时抛出），其余功能不受影响。
9. **仓库结构差异**：MOLA 3.1.0 与简报预期的 2.x 布局不同——无 `mola_cli`/`mola_lib`/`mola_gtsam_backend`/`mola_lidar_odometry`/`mola_input_kitti_dataset`；CLI 由 `mola_launcher` 提供 `mola-cli`，核心库为 `mola` + `mola_kernel`。Task 2/3 以 `mola-cli`（mola_launcher）为准。
10. **运行时注意**：mola-cli 运行需要 `source ~/mola_ws/install/setup.bash`（含各包 lib 路径）且 LD_LIBRARY_PATH 含 `~/aptroot/opt/ros/humble/lib`（MRPT 2.15.18 解包库）。
