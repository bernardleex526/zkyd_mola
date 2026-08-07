# MOLA 架构解剖笔记（zkyd_mola 参考）

> Phase 0 收官交付（Task 1–3 实测汇总，2026-08-07）。
> 对象：MOLA 3.1.0（main @ 8675666，`~/mola_ws/src/` 多仓库：mola / mola_common / mp2p_icp），ROS 2 Humble + MRPT 2.15.18（~aptroot 解包）。
> 目的：作为 Phase 1（slam_core 核心库骨架）的设计依据；所有结论均来自源码精读与实机运行，非文档转述。
> 两个颠覆性发现：**3.1.0 已无 LMR 概念**；**本构建集无 GTSAM/因子图后端**（见 §1、§3）。

---

## 1. LMR 数据表示

### 1.1 结论：3.1.0 已无 LMR（Local Map Representation）

主仓库 `~/mola_ws/src/mola`（排除 3rdparty）grep `LMR`（含 docs/）**0 命中**。2.x 的 LMR 概念被 **关键帧 + 中央地图** 架构取代：

- 接口：`mola_kernel/include/mola_kernel/interfaces/SharedKeyframeMap.h`——前端（LIO/VIO）向中央地图后端插入关键帧的 sink 接口（mixin），经 `findService<SharedKeyframeMap>()` 发现；要求线程安全。
- 实现（注释中的 `mola_mapper_3d`）在**独立仓库，本工作区未构建**——本工作区只有接口层。

### 1.2 KeyframeInsertRequest 字段（可借鉴的关键帧字段设计）

| 字段 | 类型 | 语义 |
|---|---|---|
| timestamp | mrpt::Clock::time_point | 关键帧时刻（epoch 秒 double） |
| source_frame_id | std::string | 前端名（如 "odom_lidar"）；同名源的关键帧链式连接；须与稠密路径 frame 区分（防图病态） |
| pose_in_source | CPose3DPDFGaussian | 车辆位姿在里程计源系下（均值+协方差） |
| observations | mrpt::obs::CSensoryFrame | 原始观测（点云/图像/IMU 窗口） |
| quality | double [0,1] | 前端自评质量，可缩放相对位姿因子噪声 |

关键约定：后端按**相对运动**链式连接同源关键帧（体现前端局部精度），绝对位姿仅用于锚定各源首帧；请求协方差仅供参考，因子噪声由后端自配（注释明确"后端用自己配置的噪声"）。

### 1.3 点云存储与下采样

- `mola_metric_maps` 的 `HashedVoxelPointCloud`：稀疏哈希体素地图，**插入时体素级抽稀**，每体素 SSO 数组最多 32 点；**参数名 `voxel_size`**（float）。KeyframePointCloudMap 重组参数：`merge_decimate_voxel` / `edge_overlap` / `extent_factor` / `core_fraction` / `island_merge_fraction`。

### 1.4 坐标系与时间戳约定

- 传感器位姿：`fixed_sensor_pose: "x y z yaw_deg pitch_deg roll_deg"`（欧拉角用**度**）。
- 帧约定：`base_link_frame_id`（车辆系）、`reference_frame: map`（全局系，BridgeROS2）；前端自带里程计局部系与全局系分离。
- 时间戳：MRPT `mrpt::Clock`（epoch 秒 double）；Rosbag2Dataset 默认取消息 header stamp，`use_bag_recv_time_as_timestamp: true` 时改用 bag 接收时间（`fromDouble(1e-9*ns)`）。

### 1.5 与 zkyd 版 LMR 的差异

- 我们不需要 MRPT 类型（CSensoryFrame/CPose3DPDFGaussian），改用自有 datatypes（Pose/Timestamp/PointCloud 结构体）。
- 字段可精简保留：timestamp / source_frame_id / pose(带协方差) / observations / quality——五字段设计直接借鉴。

---

## 2. 模块接口与装配机制

### 2.1 模块基类与生命周期

`mola_kernel/include/mola_kernel/interfaces/ExecutableBase.h`：

- 继承 `mrpt::system::COutputLogger` + `mrpt::rtti::CObject`（RTTI）+ enable_shared_from_this。
- 纯虚接口：`initialize(const Yaml& cfg)`、`spinOnce()`。
- `launchOrderPriority()`（默认 50）决定初始化顺序；`onQuit()` 退出前保存钩子；`exposeParameters()/changeParameters()/onParameterUpdate()` 运行时参数（v1.4+）。

### 2.2 注册与工厂（MRPT RTTI）

- 注册宏：`MOLA_REGISTER_MODULE(cls)` = `mrpt::rtti::registerClass(CLASS_ID(cls))`（各模块 .cpp 顶部，如 Rosbag2Dataset.cpp:116）。
- 实例化：`ExecutableBase::Factory(type)` 按 YAML `type` 字符串查表创建（MolaLauncherApp.cpp:218）。
- 动态库发现：`scanAndLoadLibraries()` 扫描 `MOLA_MODULES_LIB_PATH`（`mola-cli --list-modules` 可见 21 个模块库）。

### 2.3 YAML 配置 → 模块实例

- `mola-cli`（mola_launcher/apps/mola-cli.cpp）：逐文件 `mola::load_yaml_file()`（mola_yaml 支持 include / 命令 / `${ENV|default}` 变量替换），多文件 `modules` 段**合并**为同一系统。
- 模块条目：`{name, type, execution_rate, params}`；配置文件为**位置参数**（无 `--cfg` 选项）。

### 2.4 线程模型

- 每模块一个 `executor_thread`：先 `initialize(params)`，再按 `CRateTimer(execution_rate)` 周期循环 `spinOnce()`（MolaLauncherApp.cpp:412-465）。
- `enforce_initialize_one_at_a_time` 可串行化初始化；退出用 `threads_must_end_` / `requestedShutdown()` 协作 + join，`onQuit()` 在全部线程结束后调用。

### 2.5 模块间接线：进程内直连（不走 ROS 话题）

| 机制 | 说明 |
|---|---|
| 数据流 | `RawDataSourceBase` 持有 `RawDataConsumer*` 列表，`sendObservationsToFrontEnds()` 直接调用 `consumer->onNewObservation(obs)`（shared_ptr 零拷贝）；无 consumer 时每标签每 10s 警告 |
| 订阅声明 | 前端 `raw_data_source: [moduleName...]`（按 YAML `name:` 匹配） |
| 服务发现 | `nameServer_` + `findService<Interface>()`（按 C++ 接口 dynamic_pointer_cast，如 SharedKeyframeMap / NavStateFilter） |
| 可视化 | `VizInterface::register_metric()/push_metric()` + `MetricChannel`（线程安全，仅时间序列指标） |

---

## 3. 后端因子图设计

### 3.1 结论：本构建集无 GTSAM、无因子图（重要发现）

- **构建代码（.cpp/.h，排除 3rdparty 与 .git/）grep `BetweenFactor`/`noiseModel`/`gtsam`/`g2o`/`pose_graph`：0 命中**。唯一例外是 `SparseVoxelPointCloud.h:101` 的辅助函数 `g2o()`——"global→outer"体素索引换算，与 g2o 图优化库无关。`package.xml` 亦无 gtsam 依赖。
- 引用 gtsam/g2o 的内容均在 docs 与 demo 配置（非构建代码）：`docs/source/module-mola-slam-gtsam.rst`、`docs/source/demo-pose-graph-g2o-file.rst`、`mola_demos/mola-cli-launchs/work-in-progress/` 下 6 个配置（`pose_graph_g2o_file.yaml`、`kitti_monocular.yml`、`kitti_stereo.yml`、`euroc_monocular.yml`、`euroc_stereo.yml`、`rawlog_odom_and_lidar.yaml`）——均指向独立仓库模块（mola_state_estimation 等），**不在本构建集内**。

### 3.2 因子图后端的真实位置

- 状态估计/图优化后端在**独立仓库 `mola_state_estimation`**（官方文档完整构建集含它；未构建）。`SharedKeyframeMap` 注释描述的"后端按自配噪声建相对位姿因子"即指该仓库。
- 本工作区实际可用的"后端/优化"能力：`mola_metric_maps`（地图）+ **mp2p_icp**（配准 Matcher_Point2Plane/Point2Line 等 + Solver_GaussNewton/Horn/OLAE）。

### 3.3 对 Phase 1 的启示

- 里程计级 SLAM 可基于 mp2p_icp + 地图模块自研；完整 SLAM（回环/图优化）需补 mola_state_estimation（含 gtsam 依赖）或**自研内置**。
- 我们的取舍：**GTSAM 直接进核心库**（见 §6），因子语义参考 SharedKeyframeMap 注释（相对运动链式 + 前端 quality 缩放噪声 + 绝对位姿仅锚定首帧）。

---

## 4. 模块间消息协议清单

### 4.1 结论：mola_msgs 仅 6 个 .srv、**0 个 .msg**

模块间**无自定义消息**（进程内直连，见 §2.5）；6 个 srv 全部供 `mola_bridge_ros2` 外部控制用：

| srv | Request | Response | Phase 1 需要性 |
|---|---|---|---|
| MapLoad | string map_path（无扩展名） | bool success + string error_message | 可能要（加载已有图） |
| MapSave | string map_path | bool success + string error_message | 可能要（保存地图） |
| MolaRuntimeParamGet | （无） | string parameters（YAML 多行） | 调试用，可选 |
| MolaRuntimeParamSet | string parameters（YAML 多行） | bool success + string error_message | 调试用，可选 |
| RelocalizeFromStateEstimator | （无） | bool accepted | 大概率不需要 |
| RelocalizeNearPose | geometry_msgs/PoseWithCovarianceStamped pose | bool accepted | 大概率不需要 |

### 4.2 对 ROS 的外部接口（标准消息）

BridgeROS2 订阅 `PointCloud2 / LaserScan / Imu / NavSatFix / GPSFix / Odometry / PoseWithCovarianceStamped`（BridgeROS2.cpp:2352-2387），发布 MOLA 位姿/地图——外部交互全走标准 ROS 消息，内部零消息。

---

## 5. 构建与运行经验

### 5.1 依赖清单

- 系统 apt（预装验证）：libgtsam-dev 4.2.0、libyaml-cpp-dev 0.7.0、libeigen3-dev 3.4.0、libtbb-dev 2021.5、libglfw3-dev 3.3.6、ros-humble（rclcpp/rosbag2/tf2/cv-bridge 等全套）。系统 libmrpt-dev 2.4.2 **未用**（太旧）。
- 用户级解包（`apt-get download` + `dpkg -x` 到 `~/aptroot`，**无 sudo**）：MRPT 2.15.18 lib 系列（MOLA 3.1.0 官方 humble 基线）、mrpt-libros-bridge 3.5.3、mrpt-msgs、gps-msgs、libcli11-dev 2.1.2 等。
- 源码仓库：mola（3.1.0 @ 8675666，含 robin-map/imgui 子模块）、mola_common（b5c4afc，必需）、mp2p_icp（3d08ef0，必需）。

### 5.2 构建要点

```bash
export MRPT_ROOT=/home/bernardx526/aptroot/opt/ros/humble
export CMAKE_PREFIX_PATH=$MRPT_ROOT/lib/cmake:$MRPT_ROOT/share:$CMAKE_PREFIX_PATH
source /opt/ros/humble/setup.bash
cd ~/mola_ws && colcon build --cmake-args -DCMAKE_PREFIX_PATH="$MRPT_ROOT/lib/cmake;$MRPT_ROOT/share"
# 结果 21/21 包成功；全量 10–25 min，增量 73s
```

### 5.3 运行环境与 demo 要点

```bash
source /opt/ros/humble/setup.bash
source ~/mola_ws/install/setup.bash
export LD_LIBRARY_PATH=~/aptroot/opt/ros/humble/lib:$LD_LIBRARY_PATH   # MRPT 运行时
# 读 mcap 还需：export AMENT_PREFIX_PATH=~/aptroot/opt/ros/humble:$AMENT_PREFIX_PATH
mola-cli <config.yaml>        # 位置参数，无 --cfg；多文件合并 modules 段
```

- 无 DISPLAY（WSL）→ 去掉 viz 模块与 `gui_preview_sensors` 即 headless 运行。
- 日志陷阱：重定向到文件时 MRPT 日志块缓冲，快回放 demo 看似"零输出/挂起"，用 `stdbuf -oL -eL`。
- demo 实测：官方 mola_test_datasets（GitHub develop 分支，codeload tarball 153MB）的 `kitti_00_extract.rawlog`（lidar+双目+真值）与 `rslidar_fragment.mcap`（PointCloud2 ×23）回放成功；RSS ~124MB，CPU 空转 ~1.7%（31GB/20 核 WSL）。
- **自己的 livox bag 不兼容**：`mid360s_office_loop_01_0.db3` 只有 `/livox/lidar`（livox_ros_driver2/msg/CustomMsg）与 `/livox/imu`，**无 PointCloud2**；mola_input_rosbag2 的 mapTopic2Class 不支持 CustomMsg → 逐条反序列化失败（90s 无崩溃）。需先转 PointCloud2。
- nanoflann 1.9.0 < 1.10 → `IncrementalPointCloud` 为 stub（本工作区无配置实例化它，风险未触发）。

### 5.4 关键踩坑速查

| 坑 | 处理 |
|---|---|
| git 全局代理 7891 不可达 | 显式 `git -c http.proxy=http://127.0.0.1:7890`；git clone TLS 失败时改用 codeload tarball + curl |
| 系统 MRPT 2.4.2 太旧（编译失败） | apt-get download + dpkg -x 解包 2.15.18 到 ~/aptroot；**勿混装 3.0.4 系列**（头文件互相覆盖） |
| CLI11 符号链接致 PACKAGE_PREFIX_DIR 错误 | 真实复制 CLI11Config.cmake + CLI.hpp 到头文件目录 |
| MRPT 头文件 bug（TColorf→TColor） | 用户级解包头追加 `.asTColor()` |
| 环境无 mcap 存储插件 | apt-get download ros-humble-rosbag2-storage-mcap + mcap-vendor，dpkg -x 到 aptroot + AMENT_PREFIX_PATH |
| `mola-cli --cfg` 不识别 | 位置参数传 yaml |
| KITTI 官网 velodyne 下载 404/邮箱门控 | 用官方 mola_test_datasets rawlog/mcap |

---

## 6. 设计取舍清单（照搬 / 改进 / 不用）

> 依据实测修正（简报 6.4 模板基于旧版 2.x 认知）：MOLA 3.1.0 已**进程内直连**（非 ROS topic）、已**无 LMR**、后端因子图在独立仓库。

### 照搬（结论 | 理由）

| 项 | 理由 |
|---|---|
| 时间戳驱动 | MOLA 全程 mrpt::Clock epoch 秒驱动回放/同步；我们沿用单调时间戳驱动数据流 |
| YAML 配置装配 | `{name, type, execution_rate, params}` + 多文件合并 + `${ENV|default}`，简单可测；我们 spec 的配置格式同构 |
| 模块注册工厂 | MOLA_REGISTER_MODULE（RTTI 工厂）按 type 字符串实例化；我们可用简单注册表（std::function 工厂）等价实现 |
| **进程内模块直连** | 3.1.0 实测 `raw_data_source` 按名接线 + `onNewObservation()` 直接调用（shared_ptr 零拷贝）——**这正好佐证我们 spec 的"回调式输出/核心无 ROS"决策**（同源设计） |

### 改进（结论 | 理由）

| 项 | 理由 |
|---|---|
| LMR 简化为我们 datatypes | 3.1.0 已无 LMR；SharedKeyframeMap 的 KeyframeInsertRequest 五字段（timestamp/source_frame_id/pose+协方差/observations/quality）可直接借鉴为我们的 Keyframe 结构，去掉 MRPT 类型依赖 |
| **GTSAM 直接进核心库** | MOLA 把状态估计拆到独立仓库（mola_state_estimation），使用成本高；我们选择内置 GTSAM（系统已装 libgtsam-dev 4.2.0），即插即用、默认启用回环/图优化 |
| 关键帧接口补"相对链式+quality 缩放噪声"语义 | SharedKeyframeMap 注释的经验（绝对位姿仅锚定首帧、稠密/稀疏帧名区分防图病态）直接写入我们的接口文档 |

### 不用（结论 | 理由）

| 项 | 理由 |
|---|---|
| ROS topic 作模块间通信 | 3.1.0 已进程内直连；我们的回调式与其同源，核心层保持零 ROS 依赖（ROS 仅在适配层） |
| mola_viz / mola_viz_imgui | 依赖 Pangolin/ImGui/GLFW，WSL headless 不可用；我们用轻量可视化（如按需接入） |
| MRPT 依赖 | 我们零依赖策略：自有 Pose/Timestamp/PointCloud 类型，避免 ~aptroot 解包与版本混装风险 |

---

## 附：对 Phase 1 的可操作结论

1. slam_core 骨架：ExecutableBase 简化版（initialize/spinOnce + 工厂注册）——照搬 §2 模式，减 MRPT。
2. 数据流：RawDataConsumer 回调式接口（onNewObservation）——照搬 §2.5。
3. Keyframe 结构：五字段精简版（§1.2/§6 改进）。
4. 后端：GTSAM 内置进核心库（§3.3/§6 改进），因子语义参考 SharedKeyframeMap 注释。
5. 对外：MapSave/MapLoad 两个 srv 语义保留为 Phase 1 可选接口（§4）；模块间不加自定义消息。
