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

## 4. Task 2：demo 运行观察（2026-08-07）

> 结论：**自己 livox bag 不兼容（无 PointCloud2 话题），方案 B 走通**——MOLA 官方 mola_test_datasets 的 KITTI rawlog 与 rslidar mcap 均回放成功。headless 运行（WSL 无 DISPLAY，去掉 viz 模块即可）。

### 4.1 运行环境与启动方式

```bash
# 统一运行环境（脚本 task2-env.sh，等价下面三行）
source /opt/ros/humble/setup.bash
source ~/mola_ws/install/setup.bash
export LD_LIBRARY_PATH=~/aptroot/opt/ros/humble/lib:$LD_LIBRARY_PATH
# mcap 插件需要再暴露 aptroot：
export AMENT_PREFIX_PATH=~/aptroot/opt/ros/humble:$AMENT_PREFIX_PATH

mola-cli <config.yaml>     # 注意：3.1.0 用位置参数传 yaml，没有 --cfg 选项
```

- 3.1.0 无 `--cfg` 参数（`mola-cli --help` 确认），配置文件为位置参数，支持多文件合并（modules 段）。
- 无 DISPLAY → 直接去掉配置里的 `MolaViz/MolaVizImGui` 模块与 `gui_preview_sensors` 即 headless 运行。
- 陷阱：stdout 重定向到文件时 MRPT 日志走块缓冲，回放快的 demo 可能"零输出"，需 `stdbuf -oL -eL` 或管道。

### 4.2 模块清单（3.1.0 实装，`mola-cli --list-modules` + `--rtti-list-all`）

输入：`mola::BinFileDataset`（KITTI 格式 .bin 目录）、`mola::RawlogDataset`、`mola::Rosbag2Dataset`、`mola::VideoDataset`；
地图/ICP：`HashedVoxelPointCloud`、`IncrementalPointCloud`（nanoflann stub）、`KeyframePointCloudMap`、`NDT`、`OccGrid`、`SparseTrees/SparseVoxelPointCloud` + `mp2p_icp::*`；
其他：`MolaViz`、`MolaVizImGui`、`BridgeROS2`。

**无 SLAM 前端模块**：mola_demos 里 `kitti_just_replay*.yaml` 引用的 `mola::KittiOdometryDataset` 在 3.1.0 中不存在（仓库已拆分为独立仓库 mola_lidar_odometry / mola_state_estimation 等，本工作区未构建）→ 回放时日志 `Dropping observation 'lidar': no consumer is attached`（无 consumer 是预期现象，demo 仅回放）。

### 4.3 方案 A：自己的 livox bag（失败，数据格式不兼容）

- bag：`/mnt/d/slam/data/bag_ros2/bag_ros2/mid360s_office_loop_01_0.db3`（sqlite3，1.08GB，266s，55900 条）：`/livox/lidar`（livox_ros_driver2/msg/CustomMsg ×2662）、`/livox/imu`（sensor_msgs/msg/Imu ×53238）。**无 PointCloud2 话题**。
- `Rosbag2Dataset` 的 `mapTopic2Class` 只认 Imu/Image/CompressedImage/PointCloud2/LaserScan/NavSatFix/GPSFix；CustomMsg 无映射。显式 `sensors: [{topic: /livox/lidar, type: CObservationPointCloud}]` 后按 PointCloud2 线格式反序列化 CustomMsg 数据失败，逐条报错（`Fast CDR exception deserializing message of type sensor_msgs::msg::dds_::PointCloud2_`），90s 运行无崩溃、无 SLAM 输出。另因 bag 无 /tf，`lookupSensorPose` 持续告警（非致命）。配置文件：`task2/planA_bag.yaml`。
- 有意偏差：**跳过简报的 `cp bag 到 ~/bags` 步骤，直接读 `/mnt/d` 原路径**（省 1GB 复制；`ros2 bag info` 与 mola-cli 直读均验证可行，仅 9p 挂载下大文件读取稍慢）。
- 结论：**数据不兼容而非 MOLA 故障**；若要用该 bag 需先转成 PointCloud2（livox_ros_driver2 消息类型本环境也未安装）。

### 4.4 方案 A 变体（成功）：Rosbag2Dataset + 官方 rslidar mcap

- 数据：`mola_test_datasets`（GitHub MOLAorg/mola_test_datasets，develop 分支，codeload tarball 153MB）`datasets/rslidar_warehouse/rslidar_fragment.mcap`：`/rslidar_points`（PointCloud2 ×23，2.2s）。
- 前置：环境无 mcap 存储插件（`ros2 bag info -s` 只有 sqlite3）→ 无 sudo 安装：`apt-get download ros-humble-rosbag2-storage-mcap ros-humble-mcap-vendor` + `dpkg -x` 到 `~/aptroot/`，并 `export AMENT_PREFIX_PATH=~/aptroot/opt/ros/humble:$AMENT_PREFIX_PATH`。
- 运行：自动话题映射日志 `- ADDED /rslidar_points (sensor_msgs/msg/PointCloud2): as CObservationPointCloud`，23 条回放完成，`End of dataset reached` 后空转等 Ctrl-C，无崩溃。配置文件：`task2/planA_success_mcap.yaml`（headless，自动话题映射）。

### 4.5 方案 B（成功）：RawlogDataset + KITTI rawlog

- KITTI 官网 `data_odometry_velodyne/00.zip` 已改邮箱门控（download.php 表单 POST 拿不到直链，旧 S3 地址 404）→ 改用官方 mola_test_datasets 的 `datasets/kitti/kitti_00_extract.rawlog`（KITTI odometry 00 前若干帧：lidar + 双目 + 真值位姿，6.7MB）。
- 配置关键参数（配置文件 `task2/planB_kitti_rawlog.yaml`）：`execution_rate: 150`（Hz）、`time_warp_scale: 1.0`、`start_paused: false`；启动日志：`Instantiating module 'dataset_input' of type 'mola::RawlogDataset'` → `Entering main MOLA application loop` → 传感器 `lidar/image_0/image_1/ground_truth` 回放（`Dropping observation ... no consumer attached` 警告）→ `End of dataset reached! Nothing else to publish (CTRL+C to quit)`。
- 资源占用（ps 采样，31GB/20 核 WSL）：RSS 稳定 ~124MB（0.3%），CPU 回放瞬间 ~8% 后空转 1.7%。方案 A livox 跑 90s 日志 10.9MB（反序列化错误刷屏）。
- 输出物：**无文件输出**（纯回放 demo；`RawlogDataset::initialize_rds` 未调用基类、忽略通用 `export_to_rawlog` 参数，产物为终端日志。源码查证：`mola_input_rawlog/src/RawlogDataset.cpp` 的 `initialize_rds()` 为完整重载实现，未调用 `RawDataSourceBase::initialize_rds()`，故基类的 export 逻辑不生效）。

### 4.6 其他报错与处理

| 报错 | 处理 |
|---|---|
| `mola-cli --cfg` 不识别 | 3.1.0 用位置参数传 yaml |
| `git clone`（7890 代理）TLS 握手失败 | 改用 `curl codeload.github.com/.../tar.gz/refs/heads/develop` 下载 tarball |
| mcap 无存储插件 | apt-get download + dpkg -x 到 ~/aptroot + AMENT_PREFIX_PATH（同 MRPT 做法） |
| 无 DISPLAY（WSL） | 移除 viz 模块 headless 运行 |
| 重定向日志 0 字节（块缓冲假象） | `stdbuf -oL -eL` |
| nanoflann 1.9.0 风险 | **未触发**：本工作区无使用 IncrementalPointCloud 的模块/配置（stub 类存在但未被调用） |

### 4.7 遗留/建议

- 若要跑完整 SLAM（非仅回放），需在工作区补入 mola_lidar_odometry、mola_state_estimation、mola_sm_loop_closure 等独立仓库（官方文档列出的完整构建集）并重建；此属后续任务范围。
- livox bag 若要用，建议用 livox_ros_driver2 转 PointCloud2 后录制（或写转换节点）；mola_input_rosbag2 不支持 CustomMsg。

## 5. Task 3：核心源码精读（2026-08-07）

> 源码位置：`~/mola_ws/src/mola/`（主仓库）、`~/mola_ws/src/mp2p_icp/`、`~/mola_ws/src/mola_common/`。四组发现见 5.1–5.4。

### 5.1 LMR 数据表示：3.1.0 已无 LMR 概念（重要架构变化）

- 主仓库 `~/mola_ws/src/mola`（排除 3rdparty）grep `LMR`（含 docs/）**0 命中**——2.x 的 LMR（Local Map Representation）已被**关键帧 + 中央地图**架构取代。
- 替代物：`mola_kernel/include/mola_kernel/interfaces/SharedKeyframeMap.h`——前端（LIO/VIO）向中央地图后端插入关键帧的 **sink 接口**（mixin），经 `findService<SharedKeyframeMap>()` 发现：
  - `KeyframeInsertRequest` 字段：`timestamp`（mrpt::Clock::time_point）、`source_frame_id`（前端名，如 "odom_lidar"）、`pose_in_source`（CPose3DPDFGaussian，车辆位姿在里程计源系下）、`observations`（mrpt::obs::CSensoryFrame，含点云/图像/IMU）、`quality`（[0,1]）。
  - 约定：后端按**相对运动**链式连接同源关键帧（反映前端局部精度），绝对位姿仅用于锚定各源首帧；请求协方差仅供参考，噪声由后端自配；实现要求线程安全。
  - 实现（注释提到的 `mola_mapper_3d`）在**独立仓库，本工作区未构建**。
- 点云存储/下采样：`mola_metric_maps` 的 `HashedVoxelPointCloud`——稀疏哈希**体素地图**，"插入时体素级抽稀"，每体素 SSO 数组最多 32 点（SSO_MAX_POINTS_PER_VOXEL）；**参数名 `voxel_size`**（float，MRPT LOADABLEOPTS）。`KeyframePointCloudMap` 重组参数另有 `merge_decimate_voxel`、`edge_overlap`、`extent_factor`、`core_fraction`、`island_merge_fraction` 等。
- 坐标系约定：传感器位姿 `fixed_sensor_pose: "x y z yaw_deg pitch_deg roll_deg"`（度）；车辆/基准系 `base_link_frame_id`；全局系 `reference_frame: map`（BridgeROS2）；前端自带里程计局部系与全局系分离。
- 时间戳：`mrpt::Clock`（epoch 秒 double）；`Rosbag2Dataset` 默认取消息 header stamp，`use_bag_recv_time_as_timestamp: true` 时改用 bag 接收时间（`mrpt::Clock::fromDouble(1e-9*ns)`，Rosbag2Dataset.cpp:432/504/533）。

### 5.2 模块接口与装配机制

- **基类**：`mola_kernel/include/mola_kernel/interfaces/ExecutableBase.h`——继承 `mrpt::system::COutputLogger` + `mrpt::rtti::CObject`（RTTI）+ enable_shared_from_this；纯虚接口 `initialize(const Yaml&)` / `spinOnce()`；`launchOrderPriority()`（默认 50，决定初始化顺序）、`onQuit()`（退出前保存钩子）、`onParameterUpdate()` + `exposeParameters()/changeParameters()`（运行时参数，v1.4+）。
- **注册/工厂**：`MOLA_REGISTER_MODULE(cls)` = `mrpt::rtti::registerClass(CLASS_ID(cls))`（各模块 .cpp 顶部，如 Rosbag2Dataset.cpp:116）；`ExecutableBase::Factory(type)` 按 YAML `type` 字符串实例化（MolaLauncherApp.cpp:218）；动态库经 `scanAndLoadLibraries()` 扫描 `MOLA_MODULES_LIB_PATH`（--list-modules 可见）。
- **YAML→模块**：`mola-cli`（mola_launcher/apps/mola-cli.cpp）逐文件 `mola::load_yaml_file()`（mola_yaml，支持 include/命令/`${ENV|default}` 变量替换），所有文件 `modules` 段**合并**为同一系统；每条 module = {name, type, execution_rate, params}。
- **线程模型**：每模块一个 `executor_thread`：先 `initialize(params)`，再按 `CRateTimer(execution_rate)` 循环 `spinOnce()`（MolaLauncherApp.cpp:412-465）；`enforce_initialize_one_at_a_time` 可串行化初始化；退出用 `threads_must_end_` / `requestedShutdown()` 协作 + join，`onQuit()` 在全部线程结束后调用。
- **模块接线（关键）——进程内直连，不走 ROS 话题**：
  - 数据流：`RawDataSourceBase` 持有 `RawDataConsumer*` 列表，`sendObservationsToFrontEnds()` 直接调用 `consumer->onNewObservation(obs)`（shared_ptr 零拷贝；RawDataSourceBase.cpp:124）；无 consumer 时每标签每 10s 警告一次（Task 2 日志即此）。
  - 订阅声明：前端 `raw_data_source: [moduleName...]`（按 YAML `name:` 匹配，FrontEndBase::initialize 解析）。
  - 服务发现：`nameServer_` + `findService<Interface>()`（按 C++ 接口类型 dynamic_pointer_cast，如 SharedKeyframeMap/NavStateFilter）。
  - 可视化：`VizInterface::register_metric()/push_metric()` + `MetricChannel`（线程安全，仅时间序列指标）。

### 5.3 后端：本构建集无 GTSAM、无因子图（重要架构发现）

- **构建代码（.cpp/.h，排除 3rdparty 与 .git/）grep `BetweenFactor`/`noiseModel`/`gtsam`/`g2o`/`pose_graph`：0 命中**（唯一例外是 `SparseVoxelPointCloud.h:101` 的辅助函数 `g2o()`——"global→outer"体素索引换算，与 g2o 图优化库无关）；`package.xml` 亦无 gtsam 依赖。
- 引用 gtsam/g2o 的内容都在 docs 与 demo 配置（非构建代码）：`docs/source/module-mola-slam-gtsam.rst`、`docs/source/demo-pose-graph-g2o-file.rst`，以及 `mola_demos/mola-cli-launchs/work-in-progress/` 下 6 个配置（`pose_graph_g2o_file.yaml`、`kitti_monocular.yml`、`kitti_stereo.yml`、`euroc_monocular.yml`、`euroc_stereo.yml`、`rawlog_odom_and_lidar.yaml`）——均指向独立仓库模块（mola_state_estimation 等），不在本构建集内。
- 因子图/图优化后端在**独立仓库 `mola_state_estimation`**（官方文档完整构建集含它，本工作区未构建）；`SharedKeyframeMap` 注释描述的"后端按自配噪声建相对位姿因子"即指该仓库，本工作区仅有接口层。
- 本工作区实际可用的"后端/优化"能力：`mola_metric_maps`（地图） + **mp2p_icp**（配准：Matcher_Point2Plane/Point2Line 等 + Solver_GaussNewton/Horn/OLAE）。
- **结论**：Phase 1 若只做"里程计级"SLAM 可基于 mp2p_icp + 地图模块自研；要做含回环/图优化的完整 SLAM，必须补 mola_state_estimation（及其 gtsam 依赖）等仓库——建议提前评估依赖与构建时间。

### 5.4 消息协议（mola_msgs）：仅 6 个 srv、**0 个 msg**

`~/mola_ws/src/mola/mola_msgs/` 只有 `srv/` 目录（无 msg/）——模块间**无自定义消息**（进程内直连）；srv 全部供 `mola_bridge_ros2` 外部控制用：

| srv | Request | Response | Phase 1 需要性 |
|---|---|---|---|
| MapLoad | string map_path（无扩展名） | bool success + string error_message | 可能要（加载已有图） |
| MapSave | string map_path | bool success + string error_message | 可能要（保存地图） |
| MolaRuntimeParamGet | （无） | string parameters（YAML 多行） | 调试用，可选 |
| MolaRuntimeParamSet | string parameters（YAML 多行） | bool success + string error_message | 调试用，可选 |
| RelocalizeFromStateEstimator | （无） | bool accepted | 大概率不需要 |
| RelocalizeNearPose | geometry_msgs/PoseWithCovarianceStamped pose | bool accepted | 大概率不需要 |

- 对 ROS 的外部接口走**标准消息**：BridgeROS2 订阅 PointCloud2/LaserScan/Imu/NavSatFix/GPSFix/Odometry/PoseWithCovarianceStamped（BridgeROS2.cpp:2352-2387），发布 MOLA 位姿/地图。

