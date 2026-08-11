# Phase C：ROS 2 SLAM、FAST-LIO2、Open3D、TF/地图发布与 rosbag 验收实施计划

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task.

**Goal:** 实现 Lifecycle `slam_node`、FAST-LIO2 source adapter、标准 ROS 2 输出、唯一 canonical TF、地图服务以及 MID360 rosbag 自动验收，跑通 FAST-LIO2 → ScanContext → Open3D → GTSAM → 地图的真实数据链。

**Architecture:** 上游 FAST-LIO2 保持独立 ROS 2 进程，本仓库只固定依赖版本、提供参数和 launch，不复制或修改其算法源码。`FastLio2Adapter` 同步 `/Odometry` 与 `/cloud_registered_body` 生成 `LocalMapFrame`；`slam_node` 装载其余插件并拥有 `map→odom`；adapter 负责 canonical `odom→base_link`，FAST-LIO2 原生 `camera_init→body` 不进入 canonical 链。ROS publisher 在 activate 后发布，deactivate 前先停止输入并 flush。

**Tech Stack:** ROS 2 Humble、rclcpp_lifecycle、pluginlib、tf2_ros、message_filters、rosbag2_cpp、PCL I/O、Open3D 0.14、GTSAM。

**Verified inputs:**

- FAST-LIO2: `https://github.com/Ericsii/FAST_LIO_ROS2.git`，commit `2fffc570a25d0df172720bac034fbdb6a13d2162`。
- Livox ROS Driver 2: `https://github.com/Livox-SDK/livox_ros_driver2.git`，tag `1.1.3`。
- Bag: `/mnt/d/slam/data/bag_ros2/bag_ros2/mid360s_office_loop_01_0.db3`。
- Bag: 1.0GiB、266.188110893 秒、55,900 条消息；`/livox/lidar` 有 2,662 条 CustomMsg，`/livox/imu` 有 53,238 条 Imu。
- FAST-LIO2 adapter 输入固定为 `/Odometry` 和 `/cloud_registered_body`。

**Depends on:** Phase B 全部通过。

---

### Task 1：建立 ROS interfaces、固定依赖与 WSL workspace

**Files:**

- Create: `slam_ros/slam_interfaces/CMakeLists.txt`
- Create: `slam_ros/slam_interfaces/package.xml`
- Create: `slam_ros/slam_interfaces/msg/SystemStatus.msg`
- Create: `slam_ros/slam_interfaces/srv/SaveMap.srv`
- Create: `slam_ros/slam_interfaces/srv/LoadMap.srv`
- Create: `slam_ros/slam_interfaces/srv/ResetSession.srv`
- Create: `third_party/zkyd_mola_dependencies.repos`
- Create: `third_party/DEPENDENCIES.lock.md`
- Create: `scripts/setup_wsl_workspace.sh`
- Create: `system_tests/ros/test_interfaces.py`

- [ ] **Step 1: 先写接口测试**

`SystemStatus.msg` 必须包含 mode、lifecycle state、trajectory/map revision、health、late/drop/loop 计数和 active plugin class ids。三个 service 均返回 success、error_code、message；Save/Load 请求含绝对 path，Reset 请求含 preserve_loaded_map。

- [ ] **Step 2: 构建并确认接口缺失**

```bash
source /opt/ros/humble/setup.bash
colcon build --base-paths /mnt/d/slam/zkyd_mola --build-base /home/bernardx526/zkyd_mola_ws/build/phase-c --install-base /home/bernardx526/zkyd_mola_ws/install/phase-c --log-base /home/bernardx526/zkyd_mola_ws/log/phase-c --packages-select slam_interfaces
```

- [ ] **Step 3: 实现接口、lock 和 workspace 脚本**

repos 文件固定上述完整 SHA/tag。lock 记录 URL、revision、license、用途和实际 checkout。脚本创建 `/home/bernardx526/zkyd_mola_ws/src/zkyd_mola` 到 `/mnt/d/slam/zkyd_mola` 的符号链接，外部源码导入 `src/vendor`；检测到 X30/M20 overlay 时直接失败。

- [ ] **Step 4: 测试并提交**

```bash
bash /mnt/d/slam/zkyd_mola/scripts/setup_wsl_workspace.sh
source /opt/ros/humble/setup.bash
colcon build --base-paths /home/bernardx526/zkyd_mola_ws/src --build-base /home/bernardx526/zkyd_mola_ws/build/phase-c --install-base /home/bernardx526/zkyd_mola_ws/install/phase-c --log-base /home/bernardx526/zkyd_mola_ws/log/phase-c --packages-select slam_interfaces
colcon test --base-paths /home/bernardx526/zkyd_mola_ws/src --build-base /home/bernardx526/zkyd_mola_ws/build/phase-c --install-base /home/bernardx526/zkyd_mola_ws/install/phase-c --log-base /home/bernardx526/zkyd_mola_ws/log/phase-c --packages-select slam_interfaces
cd /mnt/d/slam/zkyd_mola
git add slam_ros/slam_interfaces third_party scripts/setup_wsl_workspace.sh system_tests/ros
git commit -m "build: pin ros2 slam dependencies and interfaces"
```

---

### Task 2：实现 Lifecycle slam_node 和事务插件装配

**Files:**

- Create: `slam_ros/slam_node/CMakeLists.txt`
- Create: `slam_ros/slam_node/package.xml`
- Create: `slam_ros/slam_node/include/zkyd_mola/slam_node/slam_lifecycle_node.hpp`
- Create: `slam_ros/slam_node/include/zkyd_mola/slam_node/parameter_conversion.hpp`
- Create: `slam_ros/slam_node/src/slam_lifecycle_node.cpp`
- Create: `slam_ros/slam_node/src/main.cpp`
- Create: `slam_ros/slam_node/test/test_lifecycle_launch.py`
- Create: `config/slam/mapping.yaml`

- [ ] **Step 1: 写 launch 生命周期失败测试**

验证 configure 后 inactive；activate 后 source 才订阅；deactivate 先 stop source 再 flush；错误 class/API/参数保持 unconfigured；重复 activate/deactivate 不崩溃；cleanup 释放插件 loader。

- [ ] **Step 2: 实现节点**

`on_configure` 读取 mode、frames、lateness、队列、deadline 和六类插件参数，局部加载完整 PluginSet 并配置 Engine，全部成功才保存。`on_activate` 先激活 publishers 和 Engine，最后 start source；`on_deactivate` 反序执行。Active 期间拒绝改变插件 type、frame 和算法参数，并提示停止、修改配置、重启。

- [ ] **Step 3: 构建、测试并提交**

```bash
colcon build --base-paths /mnt/d/slam/zkyd_mola --build-base /home/bernardx526/zkyd_mola_ws/build/phase-c --install-base /home/bernardx526/zkyd_mola_ws/install/phase-c --log-base /home/bernardx526/zkyd_mola_ws/log/phase-c --packages-up-to slam_node
source /home/bernardx526/zkyd_mola_ws/install/phase-c/setup.bash
colcon test --base-paths /mnt/d/slam/zkyd_mola --build-base /home/bernardx526/zkyd_mola_ws/build/phase-c --install-base /home/bernardx526/zkyd_mola_ws/install/phase-c --log-base /home/bernardx526/zkyd_mola_ws/log/phase-c --packages-select slam_node
colcon test-result --test-result-base /home/bernardx526/zkyd_mola_ws/build/phase-c --verbose
git add slam_ros/slam_node config/slam/mapping.yaml
git commit -m "feat: add lifecycle slam node"
```

---

### Task 3：实现 FastLio2Adapter source 插件

**Files:**

- Create: `slam_ros/fastlio2_adapter/CMakeLists.txt`
- Create: `slam_ros/fastlio2_adapter/package.xml`
- Create: `slam_ros/fastlio2_adapter/plugins.xml`
- Create: `slam_ros/fastlio2_adapter/plugin_description.yaml`
- Create: `slam_ros/fastlio2_adapter/include/zkyd_mola/fastlio2_adapter/fastlio2_adapter.hpp`
- Create: `slam_ros/fastlio2_adapter/src/fastlio2_adapter.cpp`
- Create: `slam_ros/fastlio2_adapter/test/test_sync.cpp`
- Create: `slam_ros/fastlio2_adapter/test/test_keyframes.cpp`
- Create: `slam_ros/fastlio2_adapter/test/test_covariance.cpp`

- [ ] **Step 1: 写同步、关键帧和校验测试**

发布可控 odom/cloud，覆盖 50ms 同步窗、缺消息超时、乱序、重复 stamp、NaN 点、非法四元数、ROS covariance 顺序转换和 QoS。关键帧阈值为平移 1.0m、旋转 0.25rad、间隔 1000ms 任一满足；id 单调，reset 后归零。

- [ ] **Step 2: 实现 adapter**

默认输入 `/Odometry`、`/cloud_registered_body`。把 FAST-LIO2 `camera_init/body` pose 解释成配置的 `odom/base_link`，点云保留 body frame；`T_base_cloud` 使用 7 元数组配置，默认 identity。adapter 是 canonical `odom→base_link` 唯一 broadcaster，不发布 `map→odom`。

- [ ] **Step 3: 构建、测试并提交**

```bash
colcon build --base-paths /mnt/d/slam/zkyd_mola --build-base /home/bernardx526/zkyd_mola_ws/build/phase-c --install-base /home/bernardx526/zkyd_mola_ws/install/phase-c --log-base /home/bernardx526/zkyd_mola_ws/log/phase-c --packages-up-to fastlio2_adapter
source /home/bernardx526/zkyd_mola_ws/install/phase-c/setup.bash
colcon test --base-paths /mnt/d/slam/zkyd_mola --build-base /home/bernardx526/zkyd_mola_ws/build/phase-c --install-base /home/bernardx526/zkyd_mola_ws/install/phase-c --log-base /home/bernardx526/zkyd_mola_ws/log/phase-c --packages-select fastlio2_adapter
git add slam_ros/fastlio2_adapter
git commit -m "feat: adapt fastlio2 outputs into keyframes"
```

---

### Task 4：发布标准输出、canonical TF 和 diagnostics

**Files:**

- Create: `slam_ros/slam_node/include/zkyd_mola/slam_node/ros_conversions.hpp`
- Create: `slam_ros/slam_node/include/zkyd_mola/slam_node/output_publishers.hpp`
- Create: `slam_ros/slam_node/include/zkyd_mola/slam_node/tf_publisher.hpp`
- Create: `slam_ros/slam_node/include/zkyd_mola/slam_node/diagnostics_publisher.hpp`
- Create: `slam_ros/slam_node/src/ros_conversions.cpp`
- Create: `slam_ros/slam_node/src/output_publishers.cpp`
- Create: `slam_ros/slam_node/src/tf_publisher.cpp`
- Create: `slam_ros/slam_node/src/diagnostics_publisher.cpp`
- Create: `slam_ros/slam_node/test/test_outputs_launch.py`
- Create: `system_tests/ros/test_tf_authority.py`

- [ ] **Step 1: 写输出和 TF 测试**

注入 fake 结果，断言 `/slam/pose`、`/slam/odometry`、`/slam/path`、`/slam/map_points`、`/map`、`/slam/loop_markers`、`/diagnostics`、`/slam/status` 类型和内容。验证 `T_map_odom = T_map_base * inverse(T_odom_base)`、canonical 链连通、Active TF age ≤500ms、`map→odom` 只有一个 publisher GID。

- [ ] **Step 2: 实现发布**

Path 按 frame 时间排序、pose 按 key 查询。map/path 使用 transient local；pose/odom reliable depth 10；地图只在 revision 变化时发布。所有 stamp 非零。插件异常、队列、timeout、TF age 和实际 class id 进入 diagnostics。

- [ ] **Step 3: 测试并提交**

```bash
colcon test --base-paths /mnt/d/slam/zkyd_mola --build-base /home/bernardx526/zkyd_mola_ws/build/phase-c --install-base /home/bernardx526/zkyd_mola_ws/install/phase-c --log-base /home/bernardx526/zkyd_mola_ws/log/phase-c --packages-select slam_node
colcon test-result --test-result-base /home/bernardx526/zkyd_mola_ws/build/phase-c --verbose
git add slam_ros/slam_node system_tests/ros/test_tf_authority.py
git commit -m "feat: publish canonical slam outputs and tf"
```

---

### Task 5：实现地图保存、加载和 session reset

**Files:**

- Create: `slam_ros/slam_node/include/zkyd_mola/slam_node/map_io.hpp`
- Create: `slam_ros/slam_node/src/map_io.cpp`
- Modify: `slam_ros/slam_node/src/slam_lifecycle_node.cpp`
- Create: `slam_ros/slam_node/test/test_map_services_launch.py`
- Create: `docs/map-format.md`

- [ ] **Step 1: 写 service 测试**

保存后必须生成非空 `map.pcd`、`map.pgm`、`map.yaml`、`trajectory.csv`、`session.json`。路径不可写、Active 时 LoadMap、格式版本/hash 错误均失败；失败不得破坏旧文件。

- [ ] **Step 2: 实现原子 I/O**

先写同目录临时文件，fsync 后 rename。`session.json` 含 format_version 1、frames、revisions、plugin ids、参数摘要、关键帧/约束数和 sha256。Load 全部验证后原子替换定位地图。Reset 只在 inactive 执行。

- [ ] **Step 3: 测试并提交**

```bash
colcon test --base-paths /mnt/d/slam/zkyd_mola --build-base /home/bernardx526/zkyd_mola_ws/build/phase-c --install-base /home/bernardx526/zkyd_mola_ws/install/phase-c --log-base /home/bernardx526/zkyd_mola_ws/log/phase-c --packages-select slam_node
git add slam_ros/slam_node docs/map-format.md
git commit -m "feat: add atomic slam map persistence"
```

---

### Task 6：建立 FAST-LIO2/MID360 bringup

**Files:**

- Create: `system_bringup/CMakeLists.txt`
- Create: `system_bringup/package.xml`
- Create: `system_bringup/launch/mapping.launch.py`
- Create: `system_bringup/config/fastlio2_mid360.yaml`
- Create: `system_bringup/config/slam_mapping.yaml`
- Create: `system_bringup/rviz/mapping.rviz`
- Create: `system_bringup/test/test_mapping_launch.py`
- Create: `docs/run-mapping.md`

- [ ] **Step 1: 写 launch 合约测试**

验证 FAST-LIO2 输入 `/livox/lidar`、`/livox/imu`，body cloud 开启；adapter 输入 `/Odometry`、`/cloud_registered_body`；slam_node 是唯一 `map→odom` authority；arguments 包含 use_sim_time、bag_path、output_dir、autostart。

- [ ] **Step 2: 构建固定上游**

```bash
source /opt/ros/humble/setup.bash
cd /home/bernardx526/zkyd_mola_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --base-paths src --build-base build/phase-c --install-base install/phase-c --log-base log/phase-c --packages-up-to system_bringup --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
```

Expected: 实际 SHA 与 lock 一致，否则脚本失败。

- [ ] **Step 3: 实现 launch、测试并提交**

FAST-LIO2 保持外部 executable，不 include、link 或 patch。launch 启动 FAST-LIO2、slam_node、lifecycle manager 和静态 sensor TF；关闭上游 PCD save。

```bash
source /home/bernardx526/zkyd_mola_ws/install/phase-c/setup.bash
colcon test --base-paths /home/bernardx526/zkyd_mola_ws/src --build-base /home/bernardx526/zkyd_mola_ws/build/phase-c --install-base /home/bernardx526/zkyd_mola_ws/install/phase-c --log-base /home/bernardx526/zkyd_mola_ws/log/phase-c --packages-select system_bringup
git add system_bringup docs/run-mapping.md
git commit -m "feat: bring up fastlio2 mid360 mapping stack"
```

---

### Task 7：把 ScanContext 候选接到 Open3D 几何回环

**Files:**

- Create: `slam_engine/include/zkyd_mola/engine/submap_builder.hpp`
- Create: `slam_engine/src/submap_builder.cpp`
- Modify: `slam_engine/src/engine.cpp`
- Modify: `slam_plugins/registration_open3d/src/open3d_gicp_registration.cpp`
- Create: `slam_tests/test_submap_builder.cpp`
- Create: `system_tests/ros/test_geometric_loop_launch.py`
- Modify: `config/slam/mapping.yaml`

- [ ] **Step 1: 写几何接受/拒绝测试**

候选子图取 anchor 前后各 5 帧。ScanContext 高分但无几何重叠时无 LOOP；真实变换满足 converged、fitness ≤0.35、overlap ≥0.30 和运动一致性时产生一个方向正确、非 identity 的 LOOP。

- [ ] **Step 2: 实现 submap、初值和信息矩阵**

所有 member key 必须有云和轨迹 pose。Open3D 初值来自 ScanContext yaw 与 odometry 相对平移。information 从 Hessian 稳定近似构造，特征值裁剪到 `[1e-3, 1e6]`，再做 SPD 校验。

- [ ] **Step 3: 测试并提交**

```bash
cmake --build /home/bernardx526/zkyd_mola_ws/build/core-release -j2
ctest --test-dir /home/bernardx526/zkyd_mola_ws/build/core-release -R SubmapBuilder --output-on-failure
source /home/bernardx526/zkyd_mola_ws/install/phase-c/setup.bash
colcon test --base-paths /mnt/d/slam/zkyd_mola --build-base /home/bernardx526/zkyd_mola_ws/build/phase-c --install-base /home/bernardx526/zkyd_mola_ws/install/phase-c --log-base /home/bernardx526/zkyd_mola_ws/log/phase-c --packages-select registration_open3d slam_node
git add slam_engine slam_plugins/registration_open3d slam_tests system_tests/ros config/slam/mapping.yaml
git commit -m "feat: verify loop closures with open3d gicp"
```

---

### Task 8：实现 MID360 rosbag 自动验收和 JSON 报告

**Files:**

- Create: `system_tests/bag_validation/CMakeLists.txt`
- Create: `system_tests/bag_validation/package.xml`
- Create: `system_tests/bag_validation/launch/bag_validation.launch.py`
- Create: `system_tests/bag_validation/zkyd_mola_bag_validation/validator.py`
- Create: `system_tests/bag_validation/zkyd_mola_bag_validation/report.py`
- Create: `system_tests/bag_validation/test/test_report_rules.py`
- Create: `scripts/run_mid360_bag_validation.sh`
- Create: `docs/validation/phase-c-report.md`

- [ ] **Step 1: 写报告规则单测**

覆盖 keyframe/回环为零、空地图、TF 超时、多 authority、Fatal、文件缺失和首尾改善边界。原始首尾差 >0.5m 时优化至少改善 20%；否则恶化不超过 0.1m。

- [ ] **Step 2: 实现非交互 runner**

检查 bag 绝对路径、大小、两个精确 topic/type/count；输出目录固定为 `/home/bernardx526/zkyd_mola_ws/artifacts/mid360-office-loop`。启动 stack、等待 Active、播放数据库、等待 EOF、flush/save、收集 diagnostics/TF/topic counts，再正常关闭。总超时 20 分钟；任一进程非零退出即失败。

- [ ] **Step 3: 运行真实 bag**

```bash
source /opt/ros/humble/setup.bash
source /home/bernardx526/zkyd_mola_ws/install/phase-c/setup.bash
bash /mnt/d/slam/zkyd_mola/scripts/run_mid360_bag_validation.sh
```

Expected: 输出非空 map.pcd、map.pgm、map.yaml、trajectory.csv、report.json。

- [ ] **Step 4: 只通过声明参数调优后 fresh 重跑**

不得放宽“至少一个几何回环”、TF authority、文件非空和改善规则。每次参数调整记录前后 metrics。

```bash
bash /mnt/d/slam/zkyd_mola/scripts/run_mid360_bag_validation.sh --fresh
python3 -m json.tool /home/bernardx526/zkyd_mola_ws/artifacts/mid360-office-loop/report.json
```

Expected: `passed` 为 true。Phase C 报告记录实际 keyframe、候选、几何回环、首尾误差、TF age、地图点数、占用格数、退出码和依赖 SHA。

- [ ] **Step 5: 提交**

```bash
git add system_tests/bag_validation scripts/run_mid360_bag_validation.sh docs/validation/phase-c-report.md system_bringup/config config/slam
git commit -m "test: validate full slam chain on mid360 bag"
```

## Phase C 完成门槛

- 固定依赖能 fresh 构建，且没有复用本机 X30/M20 源码或 overlay。
- bag 产生关键帧、至少一个 Open3D 验证 LOOP、优化轨迹、3D/2D 地图和五个非空文件。
- canonical TF 连通、age ≤500ms、`map→odom` 唯一。
- Lifecycle、服务、诊断和正常退出均通过自动测试。
- 真实 bag `report.json` 的 `passed` 为 true 后才进入 Phase D。
