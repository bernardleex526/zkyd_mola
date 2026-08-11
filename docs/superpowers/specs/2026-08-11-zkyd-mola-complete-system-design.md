# zkyd_mola 完整模块化建图、定位、导航与 ROS 2 桥接设计

- 状态：已逐节评审确认，等待书面规格复核
- 日期：2026-08-11
- 目标仓库：`D:\slam\zkyd_mola`
- 目标环境：WSL2 Ubuntu 22.04、ROS 2 Humble

## 1. 背景与决策

现有仓库是一个 Phase 0–1 纯 C++ SLAM 原型，已经证明了模块接口、GTSAM 后端和合成回环的基本可行性，但尚未形成可用于真实数据和导航的完整系统。审查确认了地图未使用优化轨迹、乱序约束按到达顺序建立、生命周期污染、配置异常、PRIOR 虚假节点等问题，同时确认 ROS 2 桥接、动态插件、真实 FAST-LIO2/Open3D、Nav2 和 rosbag 验收尚未实现。

本设计采用以下已经确认的决策：

1. 新系统从 `zkyd_mola` 独立设计和实现，不复制本机 X30/M20 工程代码。
2. 允许并明确依赖上游 FAST-LIO2、Open3D、GTSAM、ROS 2 和 Nav2。
3. X30 + MID360、M20 腿轮机器人资料仅用于了解消息、TF、传感器和控制需求。
4. 第一版以 MID360 rosbag 的真实 SLAM 数据链和确定性导航仿真为验收对象，不接真机运动控制。
5. 插件切换采用“修改配置后重启加载”，不支持运行中热切换。
6. 采用混合式插件架构：SLAM 核心接口保持纯 C++，`slam_node` 动态加载 SLAM 插件；FAST-LIO2 保持外部 ROS 2 节点；导航使用 Nav2 原生插件体系。
7. 第一版支持建图、已有地图定位、导航三个互斥模式，不支持边建图边导航。

## 2. 目标

### 2.1 功能目标

- 修复现有全部 P 级问题，并为每个缺陷增加回归测试。
- 建立纯 C++、稳定、带版本的数据和插件契约。
- 通过 ROS 2 pluginlib 从独立 `.so` 动态加载 SLAM 算法插件。
- 接入上游 FAST-LIO2，适配其 odometry 和局部点云输出。
- 使用 ScanContext 搜索回环候选，使用 Open3D ICP/GICP 做几何验证和相对位姿估计。
- 使用 GTSAM 维护关键帧图并输出带 revision 的优化轨迹。
- 根据优化轨迹重建三维体素地图，并投影为 Nav2 可用的二维 OccupancyGrid。
- 由 `slam_node` 发布 Pose、Odometry、Path、3D Map、2D Map、TF 和诊断状态。
- 支持地图保存和加载。
- 使用 Nav2 原生 Planner、Controller、Costmap 和 Behavior 插件完成模块化导航。
- 提供确定性运动学仿真器，完成可重复的导航控制闭环。
- 对 MID360 rosbag 和导航仿真提供自动化验收及机器可读报告。

### 2.2 架构目标

- 算法实现与编排器分离。
- ROS 类型与核心数据类型分离。
- GTSAM、Open3D、Nav2 等重依赖互相隔离。
- 实现类型和配置实例分离，允许同一插件类创建多个独立实例。
- 插件错误、超时、加载失败和降级状态可观察。
- 所有坐标系、时间戳、协方差和地图 revision 语义明确。

## 3. 非目标

- 不复制本机已有 X30/M20 项目的源代码。
- 不修改 FAST-LIO2、Open3D、GTSAM 或 Nav2 的上游算法源码。
- 不实现运行中热切换插件。
- 不实现边建图边导航。
- 不实现 X30/M20 真机控制协议。
- 不进行真机安全认证、外参标定或运动学参数标定。
- 不重新实现 Nav2 已提供的规划器、控制器、代价地图和行为树算法。
- 不承诺第一版具备跨进程/跨机器的核心模块分布式运行能力。

## 4. 总体架构

```text
upstream FAST-LIO2 node
  ├─ nav_msgs/Odometry
  └─ sensor_msgs/PointCloud2
              │
              ▼
┌──────────────────────────────────────────────────────────┐
│ slam_node (ROS 2 LifecycleNode)                          │
│  ├─ plugin manager                                      │
│  ├─ FastLio2Adapter (LmrSourcePlugin)                    │
│  ├─ Engine + reorder buffer + lifecycle                  │
│  ├─ LoopDetectorPlugin                                   │
│  ├─ RegistrationPlugin                                   │
│  ├─ BackendPlugin                                        │
│  ├─ GlobalMapPlugin                                      │
│  └─ MapProjectionPlugin                                  │
└──────────────────────────────────────────────────────────┘
  ├─ map→odom TF
  ├─ pose / odometry / path
  ├─ 3D map / OccupancyGrid
  └─ diagnostics
              │
              ▼
┌──────────────────────────────────────────────────────────┐
│ navigation_supervisor + Nav2                            │
│  ├─ Planner plugins                                     │
│  ├─ Controller plugins                                  │
│  ├─ Costmap plugins                                     │
│  ├─ Behavior plugins                                    │
│  └─ NavigateToPose action / cmd_vel                     │
└──────────────────────────────────────────────────────────┘
```

### 4.1 包与 target 划分

```text
zkyd_mola/
├─ slam_core_api/            纯 C++ 数据类型、状态、错误和插件契约
├─ slam_engine/              纯 C++ 调度、乱序处理、图/地图编排
├─ slam_plugins/
│  ├─ backend_gtsam/         GTSAM BackendPlugin
│  ├─ detector_scancontext/  ScanContext LoopDetectorPlugin
│  ├─ registration_open3d/   Open3D RegistrationPlugin
│  ├─ map_voxel/             GlobalMapPlugin
│  └─ projection_occupancy/  MapProjectionPlugin
├─ slam_ros/
│  ├─ slam_ros_api/          ROS 相关 LmrSourcePlugin 契约
│  ├─ slam_node/             LifecycleNode 与类型化插件加载器
│  ├─ fastlio2_adapter/      FAST-LIO2 适配插件
│  └─ slam_interfaces/       SaveMap/LoadMap 服务与状态消息
├─ nav/
│  ├─ navigation_supervisor/ 定位健康门控与安全停车
│  ├─ nav_bringup/           Nav2 配置与 launch
│  └─ kinematic_simulator/   确定性导航仿真节点
├─ system_bringup/           mapping/localization/navigation/validation launch
├─ system_tests/             插件、rosbag、TF、地图和导航系统测试
├─ config/                   系统级示例配置
└─ docs/                     架构、接口、运行和验收文档
```

`slam_core_api` 和 `slam_engine` 同时提供独立 CMake 构建。ROS 包通过 ament/colcon 消费其导出 target。每个重依赖算法位于独立共享库，禁用或未安装该依赖时不影响其他插件构建。

## 5. 核心数据契约

### 5.1 标识与时间

- `KeyframeId`：`uint64_t`，在一个 session 内单调递增且唯一。
- `TimestampNs`：`int64_t`，表示 ROS/Unix epoch 纳秒。
- 图节点、约束和轨迹以 `KeyframeId` 关联，时间戳只用于排序和同步。
- 禁止继续以 `double timestamp` 作为 map key 或图节点身份。

### 5.2 核心类型

```cpp
using KeyframeId = std::uint64_t;
using RevisionId = std::uint64_t;
using TimestampNs = std::int64_t;

struct Pose3D {
  Eigen::Quaterniond q;
  Eigen::Vector3d t;
};

struct OdometryEstimate {
  TimestampNs timestamp_ns;
  std::string odom_frame;
  std::string base_frame;
  Pose3D T_odom_base;
  Eigen::Matrix<double, 6, 6> covariance;
  double quality;
};

struct LocalMapFrame {
  KeyframeId keyframe_id;
  TimestampNs timestamp_ns;
  std::string odom_frame;
  std::string base_frame;
  std::string cloud_frame;
  Pose3D T_odom_base;
  PointCloud local_cloud;
  Eigen::Matrix<double, 6, 6> odom_covariance;
  double quality;
};

struct RelativeConstraint {
  ConstraintType type;
  KeyframeId from;
  KeyframeId to;
  Pose3D T_from_to;
  Eigen::Matrix<double, 6, 6> information;
  double score;
};

struct TrajectoryRevision {
  RevisionId revision_id;
  std::map<KeyframeId, Pose3D> T_map_base_by_keyframe;
};

struct MapRevision {
  RevisionId revision_id;
  std::string frame_id;
  PointCloud points;
};

struct OccupancyGrid2D {
  RevisionId revision_id;
  std::string frame_id;
  double resolution_m;
  std::uint32_t width;
  std::uint32_t height;
  Pose3D origin;
  std::vector<std::int8_t> cells;  // -1 unknown, 0 free, 100 occupied
};

enum class ErrorCode {
  Ok,
  InvalidState,
  InvalidConfig,
  InvalidData,
  PluginNotFound,
  PluginApiMismatch,
  QueueFull,
  Timeout,
  DependencyFailure,
  InternalError
};

struct Status {
  ErrorCode code;
  std::string module_instance;
  std::string operation;
  std::string message;
};

template <typename T>
struct Result {
  Status status;
  std::optional<T> value;
};

enum class HealthState { Healthy, Degraded, Error };

struct ModuleHealth {
  HealthState state;
  TimestampNs updated_at_ns;
  ErrorCode last_error;
  std::string message;
};

using ParameterValue = std::variant<
    bool, std::int64_t, double, std::string,
    std::vector<std::int64_t>, std::vector<double>, std::vector<std::string>>;
using ParameterMap = std::map<std::string, ParameterValue>;

struct LoopCandidate {
  KeyframeId keyframe_id;
  double descriptor_score;
  Pose3D initial_guess;
};

struct LocalSubmap {
  KeyframeId anchor_keyframe_id;
  std::vector<KeyframeId> member_keyframes;
  PointCloud points_in_anchor_frame;
};

struct RegistrationResult {
  bool converged;
  Pose3D T_candidate_current;
  Eigen::Matrix<double, 6, 6> information;
  double fitness;
  double overlap;
};
```

所有 6 维 covariance/information 矩阵统一采用 GTSAM `Pose3` 切空间顺序
`[rotation_x, rotation_y, rotation_z, translation_x, translation_y, translation_z]`。
适配器负责从 ROS 消息顺序转换；跨模块传递前必须检查四元数已归一化，且位姿、矩阵和点云坐标均为有限值。

### 5.3 坐标语义

- `LocalMapFrame.local_cloud` 保持在 `cloud_frame` 中。
- 适配器必须提供可查询的 `T_base_cloud` 静态外参。
- `LocalMapFrame.T_odom_base` 是原始前端结果，进入 Engine 后不可修改。
- Backend 输出 `T_map_base`。
- 地图投点使用 `T_map_base × T_base_cloud × point_cloud`。
- GlobalMap 禁止使用原始 `T_odom_base` 生成优化后地图。

## 6. 插件契约与动态加载

### 6.1 插件类型

| 插件 | 输入 | 输出 | 典型实现 |
|---|---|---|---|
| `LmrSourcePlugin` | ROS odom/point cloud | `LocalMapFrame` | FastLio2Adapter |
| `LoopDetectorPlugin` | 当前帧、历史描述子 | 回环候选 keyframe | ScanContext |
| `RegistrationPlugin` | 当前帧、候选子图、初值 | 相对位姿、信息矩阵、质量 | Open3D GICP |
| `BackendPlugin` | keyframe、ODOM/LOOP/PRIOR | `TrajectoryRevision` | GTSAM |
| `GlobalMapPlugin` | LMR 集合、优化轨迹 | `MapRevision` | VoxelGlobalMap |
| `MapProjectionPlugin` | `MapRevision` | 二维 occupancy 数据 | HeightFilteredProjection |

核心插件采用同步、可测试的小接口；异步和线程调度由 Engine 负责：

```cpp
class PluginBase {
 public:
  virtual std::uint32_t apiVersion() const = 0;
  virtual Status configure(const ParameterMap&) = 0;
  virtual Status resetSession() = 0;
  virtual Status start() = 0;
  virtual Status stop() = 0;
  virtual ModuleHealth health() const = 0;
};

class LoopDetectorPlugin : public PluginBase {
 public:
  virtual Status addFrame(const LocalMapFrame&) = 0;
  virtual Result<std::vector<LoopCandidate>> detect(const LocalMapFrame&) = 0;
};

class RegistrationPlugin : public PluginBase {
 public:
  virtual Result<RegistrationResult> align(
      const LocalMapFrame& current,
      const LocalSubmap& candidate,
      const Pose3D& initial_guess) = 0;
};

class BackendPlugin : public PluginBase {
 public:
  virtual Status addKeyframe(const LocalMapFrame&) = 0;
  virtual Status addConstraint(const RelativeConstraint&) = 0;
  virtual Result<TrajectoryRevision> optimize() = 0;
};

class GlobalMapPlugin : public PluginBase {
 public:
  virtual Result<MapRevision> rebuild(
      const std::vector<LocalMapFrame>&,
      const TrajectoryRevision&) = 0;
};

class MapProjectionPlugin : public PluginBase {
 public:
  virtual Result<OccupancyGrid2D> project(const MapRevision&) = 0;
};
```

`ParameterMap` 是只包含 bool、int64、double、string 及其数组的纯 C++ variant map；
`slam_node` 负责把 ROS 参数转换为 `ParameterMap`。`LmrSourcePlugin` 位于 `slam_ros_api`，
接收 LifecycleNode 的 node interfaces 并通过回调发射 `LocalMapFrame`，因此不会把 rclcpp 类型带入核心 API。

### 6.2 Manifest 与版本

每个插件包必须包含：

- 独立 `.so`；
- pluginlib XML manifest；
- 唯一 class id；
- `api_version=1`；
- 插件能力描述；
- 参数 schema；
- install/export 规则；
- 单元测试和契约测试。

加载器按插件类型分别实例化，禁止从通用 `Module*` 做运行时向下转换。API 版本不一致、class id 重复、manifest 缺失、类型错误或参数校验失败都必须使 `slam_node` 保持 Inactive，并返回结构化错误。

### 6.3 配置格式

```yaml
slam_node:
  ros__parameters:
    mode: mapping
    max_lateness_ms: 100
    plugins:
      source:
        name: front_end
        type: zkyd_mola/FastLio2Adapter
        params:
          odometry_topic: /fastlio/odometry
          local_cloud_topic: /fastlio/cloud_body
          keyframe_distance_m: 1.0
          keyframe_rotation_rad: 0.25
          keyframe_max_interval_ms: 1000
      detector:
        name: loop_detector
        type: zkyd_mola/ScanContextDetector
      registration:
        name: loop_registration
        type: zkyd_mola/Open3dGicpRegistration
      backend:
        name: pose_graph
        type: zkyd_mola/GtsamBackend
      global_map:
        name: global_voxel_map
        type: zkyd_mola/VoxelGlobalMap
      projection:
        name: occupancy_projection
        type: zkyd_mola/HeightFilteredProjection
```

实现类型 `type` 与配置实例 `name` 分离。同一 class id 可以用不同实例名创建多个独立对象。插件只在节点未激活时加载和卸载；配置变更通过停止、重新配置、重启生效。

## 7. Engine、调度与生命周期

### 7.1 状态机

```text
Created → Configured → Inactive → Active → Inactive → Finalized
```

- 配置加载具有事务性：所有插件创建、API 检查和参数验证成功后才替换当前配置。
- Engine reset 在插件 activate 和 ROS 订阅激活前完成。
- 每个新 session 清空重排缓冲、关键帧、约束、回环索引、地图、revision、查询计数和 degraded 状态。
- 未配置状态调用 activate/feed/stop 返回 `InvalidState`，禁止空指针解引用。
- ROS 输入订阅最后激活，输出 publisher 和 Engine 必须先准备完成。

### 7.2 乱序缓冲

Engine 维护按 `TimestampNs` 排序的重排缓冲区：

1. 收到帧后更新 `max_seen_timestamp`。
2. 水位线为 `max_seen_timestamp - max_lateness`。
3. 只有时间戳不大于水位线的帧才能按升序提交。
4. ODOM 因子只连接相邻的已提交 keyframe。
5. 已越过水位线才到达的旧帧被丢弃，增加 `late_frame_dropped` 计数并发布诊断。
6. 重复 keyframe id 或重复来源时间戳被拒绝。
7. `deactivate()`、rosbag EOF 和显式 flush 会按升序提交剩余帧。

不支持在约束已经提交后插入旧帧并重连图拓扑。

### 7.3 工作队列与故障隔离

- 输入重排、回环检索、精配准、后端和地图分别使用有界队列。
- GTSAM Backend 在单一串行执行器上运行。
- 检索/配准队列满时丢弃非关键查询并记录指标，不丢弃关键帧主链。
- LoopDetector 或 Registration 失败时系统降级为纯里程计。
- Backend 失败使 `slam_node` 进入 Error；GlobalMap 失败停止地图发布但保留最后有效轨迹并报告 Error。
- 插件调用异常统一转换为 `ModuleError`，包含插件实例、操作、错误码和消息。
- 超时看门狗保持 ROS 控制线程可响应；进程内永久阻塞的插件被标记为不可恢复，需要重启节点，不承诺在同一进程内强制终止线程。

## 8. 后端与地图正确性

### 8.1 GTSAM Backend

- `addKeyframe()` 创建 keyframe 节点。
- ODOM/LOOP 约束只引用已知且不同的 keyframe id。
- PRIOR 只引用 `to` keyframe，不创建无语义的 `from` key。
- 自动 gauge prior 与外部显式 prior 分开管理。
- 信息矩阵必须全部有限、对称且正定，否则约束被拒绝。
- 优化输出必须包含单调递增的 `revision_id`。
- 轨迹结果按 keyframe id 关联，时间排序只用于发布 Path。

### 8.2 GlobalMap

第一版使用全量重建保证正确性：

1. 收到新的 `TrajectoryRevision`。
2. 验证每个用于地图的 LMR 都存在优化位姿。
3. 清空当前构建缓冲。
4. 使用优化 `T_map_base` 和静态 `T_base_cloud` 投影每个局部点云。
5. 体素下采样并生成同 revision 的 `MapRevision`。
6. 构建完成后原子替换对外地图快照。

禁止把完整历史 LMR 重复追加到已有地图。后续增量子图优化必须保持同样的 revision 和幂等语义，但不属于第一版交付。

## 9. 回环检测与 Open3D 精配准

```text
current LocalMapFrame
  → ScanContext descriptor/query
  → temporal and spatial candidate gates
  → candidate local submap assembly
  → Open3D ICP/GICP
  → fitness + overlap + convergence + motion consistency
  → RelativeConstraint(LOOP)
```

- ScanContext 只生成候选，不直接产生后端约束。
- 当前帧和候选周围的局部关键帧拼成子图。
- Open3D 使用候选姿态作为初值，输出 `T_candidate_current`。
- 只有收敛、fitness、overlap、最大平移/旋转和图一致性全部通过才提交 LOOP。
- 信息矩阵由配准残差/Hessian 的可用近似生成并做正定检查。
- identity 回环近似被移除。
- 回环查询按距离、旋转或最长时间触发，不再硬编码每 N 帧。

## 10. ROS 2 `slam_node`

### 10.1 FAST-LIO2 适配

FAST-LIO2 作为上游 ROS 2 节点运行。`FastLio2Adapter` 重新实现以下功能：

- 订阅可配置的 `nav_msgs/msg/Odometry` 和 `sensor_msgs/msg/PointCloud2`；
- 使用时间缓存将 odometry 与局部/机体系点云关联；
- 验证 frame、时间差、四元数、协方差和点云有效性；
- 转换为核心 `LocalMapFrame`；
- 按距离、旋转和最长时间生成关键帧；
- 输出同步丢失、数据过期和 frame 不匹配诊断。

适配器不依赖本机 X30/M20 工程的 topic 常量或 launch 文件。默认 topic 仅作为示例，所有名称都可 remap/配置。

### 10.2 标准输出

| 名称 | 类型 | QoS/语义 |
|---|---|---|
| `/slam/pose` | `PoseWithCovarianceStamped` | 最新 map 系定位 |
| `/slam/odometry` | `nav_msgs/Odometry` | map 系优化里程计 |
| `/slam/path` | `nav_msgs/Path` | 最新轨迹 revision |
| `/slam/map_points` | `sensor_msgs/PointCloud2` | transient-local，最新 3D MapRevision |
| `/map` | `nav_msgs/OccupancyGrid` | transient-local，Nav2 输入 |
| `/slam/loop_markers` | `visualization_msgs/MarkerArray` | 回环候选/接受/拒绝 |
| `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | 插件、队列、TF、地图状态 |

服务：

- `/slam/save_map`：保存 PCD、PGM、YAML、轨迹和元数据。
- `/slam/load_map`：仅在 Inactive 状态加载地图。
- `/slam/reset_session`：仅在 Inactive 状态清空 session 数据。

### 10.3 TF 权限

统一 TF 树：

```text
map → odom → base_link → imu_link / lidar_link
```

- FAST-LIO2 或其 ROS 适配层负责 `odom→base_link`，两者中只能有一个 authority；若适配层负责规范化 frame，必须关闭上游等价 TF 发布。
- `slam_node` 是唯一 `map→odom` 发布者。
- `map→odom = T_map_base × inverse(T_odom_base)`，两项必须来自同一 keyframe 时间戳。
- URDF/robot_state_publisher 是 `base_link→sensor` 静态外参的唯一来源。
- 节点激活前检查 TF authority 和 frame 连通性；发现重复 authority 时拒绝 Active。

## 11. 系统运行模式

### 11.1 Mapping

- FAST-LIO2 + source adapter + detector + registration + backend + global map + projection。
- 发布优化轨迹和地图。
- 允许保存地图。
- 不启动 Nav2。

### 11.2 Localization

- 加载已保存的 3D/2D 地图。
- FAST-LIO2 提供局部 odometry。
- Open3D 对已有地图进行初始化和周期校正。
- Backend 维护当前 session 的约束与 `map→odom`。
- 不修改持久地图。

### 11.3 Navigation

- 在 Localization 健康且地图、TF 就绪后启动 Nav2。
- `navigation_supervisor` 持续监控定位健康、TF 和地图。
- 定位失效时取消目标并在 500ms 内使速度命令归零。

### 11.4 Validation

- 所有节点启用 `use_sim_time`。
- 自动播放输入 bag、收集指标、保存输出并退出。
- 非交互式返回码表示验收成功或失败。

## 12. 模块化导航

导航使用 Nav2 原生插件，不增加重复包装层。至少提供两组配置：

### 12.1 组合 A

- Planner：`nav2_navfn_planner/NavfnPlanner`
- Controller：`nav2_regulated_pure_pursuit_controller/RegulatedPurePursuitController`

### 12.2 组合 B

- Planner：`nav2_smac_planner/SmacPlanner2D`
- Controller：`nav2_mppi_controller/MPPIController`

Costmap 由配置选择 StaticLayer、ObstacleLayer/VoxelLayer 和 InflationLayer。算法切换只修改 YAML 并重启，不修改 `navigation_supervisor` 或 SLAM 源码。

### 12.3 Navigation Supervisor

Supervisor 负责：

- 检查 `/map`、`map→odom→base_link` 和定位健康；
- 控制 Nav2 Lifecycle Manager 的启动时机；
- 定位或 TF 失效时取消活动目标；
- 输出独立安全零速度；
- 发布系统级诊断和失败原因；
- 恢复后需要显式重新发送目标，不自动恢复旧目标。

## 13. 确定性导航仿真

`kinematic_robot_simulator` 是新实现的测试节点：

- 订阅 `/cmd_vel`；
- 用差速运动学按 simulated time 积分；
- 发布 `/odom` 和 `odom→base_link`；
- 对二维测试地图执行确定性激光射线投射并发布 `/scan`；
- 检测机器人 footprint 与占据栅格碰撞；
- 支持固定种子噪声；
- 支持定位健康丢失、TF 中断和 odometry 停止故障注入。

仿真使用测试专用 `GroundTruthLocalizationPlugin` 验证导航编排。该插件只随测试构建，不进入生产配置。真实 Open3D 定位由 rosbag 验收独立验证。

## 14. 错误处理与可观察性

### 14.1 统一错误模型

错误至少包含：

- 错误码；
- 模块类型与实例名；
- 生命周期阶段；
- 操作名称；
- 时间戳；
- 可读消息；
- 是否可降级/可重试。

### 14.2 诊断指标

- 插件实际 class id、API 版本和状态；
- 输入帧率、同步成功率、迟到/重复/无效帧计数；
- 各工作队列深度、丢弃量和处理延迟；
- 回环候选、配准接受/拒绝数量和原因；
- 图节点、因子、优化耗时和 revision；
- 地图点数、体素数、构建耗时和 revision；
- TF 年龄与断连次数；
- 导航目标状态、重规划次数、停止延迟和碰撞状态。

日志不得吞掉异常。`stop/deactivate` 失败必须出现在 diagnostics 和验收报告中。

## 15. 测试与验收

### 15.1 核心回归测试

必须覆盖：

- 地图点使用优化位姿而非原始 odometry 位姿；
- 同一 trajectory revision 重建两次结果幂等；
- 乱序 `[0.1, 3.0, 2.0, 1.5]` 在足够窗口内产生时间相邻 ODOM 边；
- 水位线后的迟到帧被拒绝且计数；
- 重复 start/stop 不保留回环库、地图、计数或 degraded 状态；
- 坏 YAML、错误类型、非法参数和错误生命周期不崩溃；
- PRIOR 不创建虚假 key；
- 非有限/非正定信息矩阵被拒绝；
- 插件异常被正确归属；
- 队列满和超时产生预期降级。

### 15.2 插件测试

- 每类 Loader 能发现并加载有效测试插件。
- 仅修改 YAML 可切换同类测试插件。
- API 版本、类型、manifest 和参数错误均快速失败。
- 不安装 Open3D 时核心、GTSAM 和其他插件仍可构建。
- 不安装 GTSAM 时核心、Open3D 和其他插件仍可构建。

### 15.3 MID360 rosbag 验收

输入：

```text
/mnt/d/slam/data/bag_ros2/bag_ros2/mid360s_office_loop_01_0.db3
```

流程：

1. 启动上游 FAST-LIO2。
2. 启动 `slam_node` mapping 配置。
3. 播放 Livox CustomMsg + IMU bag。
4. 等待 EOF 并 flush。
5. 保存地图、轨迹和报告。

通过条件：

- FAST-LIO2 odometry 和局部点云持续输出；
- source adapter 生成有效关键帧；
- 至少一个回环通过 Open3D 几何验证；
- 若原始首尾位置差大于 0.5m，优化后首尾位置差至少改善 20%；否则优化结果不得比原始结果恶化超过 0.1m；
- `/slam/path`、`/slam/map_points`、`/map` 均非空；
- `map→odom→base_link` 连通，Active 期间 TF 年龄不超过 500ms；
- 只有一个 `map→odom` authority；
- 输出 PCD、PGM、YAML、轨迹和 JSON 报告且文件非空；
- 无 Fatal 诊断，节点正常退出。

该 bag 没有真值，因此不使用它计算 ATE。ATE 使用带真值的合成/仿真轨迹测试。

### 15.4 导航仿真验收

两组 Planner/Controller 组合分别满足：

- 到达误差小于 0.25m；
- 路径不穿越占据栅格；
- 仿真器没有碰撞事件；
- 目标取消后 500ms 内速度归零；
- 定位健康 false 后取消目标并在 500ms 内归零；
- 不可达目标返回明确失败；
- 插件加载失败时 Nav2 不进入 Active；
- 报告包含路径长度、耗时、重规划次数、最小障碍距离和最终误差。

## 16. WSL 构建与工作区

- 源码唯一位置：`D:\slam\zkyd_mola`。
- WSL 源码路径：`/mnt/d/slam/zkyd_mola`。
- `build/install/log` 放在 WSL ext4 工作目录 `/home/bernardx526/zkyd_mola_ws/`。
- WSL 工作区中的 `src/zkyd_mola` 指向 `/mnt/d/slam/zkyd_mola`，不复制第二份可编辑源码。
- 核心验证：独立 CMake + CTest。
- ROS 验证：colcon + ament + launch_testing。
- 上游依赖通过版本化 dependency manifest 固定来源和提交，构建报告记录实际版本与许可证。
- 现有 X30/M20 工作区不加入 include、link、AMENT_PREFIX_PATH 或 source overlay。

## 17. 实施分期

### Phase A：核心正确性

- 迁移核心数据契约。
- 修复 F-01 至 F-09。
- 建立状态机、重排水位线和全量地图重建。
- Release、告警编译、UBSan 和回归测试通过。

### Phase B：动态插件

- 建立六类接口、manifest、版本和 Loader。
- 拆分 GTSAM、ScanContext、Open3D、VoxelMap、Projection 独立共享库。
- 完成插件契约和依赖隔离测试。

### Phase C：ROS 2 SLAM

- 实现 Lifecycle `slam_node`。
- 实现 FAST-LIO2 adapter。
- 完成 Open3D 几何回环、TF、地图、服务和 rosbag 验收。

### Phase D：Nav2 与仿真

- 实现 navigation supervisor 和仿真器。
- 建立两组 Nav2 插件配置。
- 完成导航、取消、故障和不可达目标验收。

### Phase E：完整系统验收

统一入口：

```bash
colcon test
ros2 launch zkyd_system_bringup bag_validation.launch.py
ros2 launch zkyd_system_bringup navigation_sim_validation.launch.py
```

最终报告汇总构建、单测、插件、rosbag SLAM、TF、地图、导航和故障注入结果。

## 18. 完成定义

当且仅当以下条件全部满足，探索方案才可称为“完整模块化建图、定位、导航与 ROS 2 桥接系统”：

- Phase A 至 E 的自动化验收全部通过；
- 配置切换能够选择 SLAM 和 Nav2 算法插件；
- 地图严格由优化轨迹生成；
- 乱序输入不会生成到达顺序因子链；
- FAST-LIO2/Open3D/GTSAM 真实数据链跑通；
- ROS 2 标准输出和唯一 TF authority 正确；
- MID360 rosbag 产生完整输出和报告；
- 两组 Nav2 插件组合均完成仿真导航；
- 定位失效、取消、不可达目标和插件失败具有确定行为；
- 核心、插件和 ROS 包文档足以让新环境从零构建运行。

该完成定义不代表真机量产就绪。X30/M20 控制、硬件标定、真实安全停车链路和现场耐久测试属于后续独立项目。
