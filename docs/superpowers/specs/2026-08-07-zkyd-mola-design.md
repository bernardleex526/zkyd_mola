# zkyd_mola 架构设计文档

- 日期：2026-08-07
- 状态：已评审（设计确认）
- 关联仓库：`D:\slam\zkyd_mola`（独立 git 仓库）

## 1. 背景与动机

构建一个借鉴 MOLA（Modular Optimization-based framework for Localization and mApping）核心思想的**模块化 SLAM 编排框架**，作为团队架构研究与技术储备。

当前环境：

- ROS 2 Humble（WSL2 + Ubuntu，Windows 侧 D:\slam 为代码与数据目录）
- 现有算法：FAST-LIO2（LiDAR+IMU 紧耦合里程计）、open3d_loc（Open3D 重定位，尚未装好）、Odin 机器人驱动（含重定位指南）、M20 腿轮机器人工程
- 数据：rosbag2 数据集位于 `D:\slam\data\bag_ros2`
- MOLA 接触程度：仅看过文档，未编译运行

## 2. 目标与非目标

### 目标

1. **模块化即插即用**：换前端 / 后端 / 重定位算法 = 改配置一行，模块接口不变
2. **以 ROS 2 为基础集成**（2026-08-07 方向修订）：`slam_core` 为可独立编译测试的算法库（零 ROS 依赖，Phase 1 已交付、保留）；系统集成以 ROS 2 生态为底座 —— 节点化封装（launch 启动）、参数走 ROS 2 param、传感器走话题订阅、输出走话题 / TF / RViz、评测走 rosbag。模块间保持进程内回调装配（不改为话题通信，理由见第 3 节）
3. **真实算法落地**：FAST-LIO2（里程计）+ Open3D 重定位（回环）真实接入并跑通闭环 SLAM 全流程
4. **模态支持**：LiDAR+IMU 优先（FAST-LIO2 适配器）；预留视觉 / 纯 LiDAR 前端接口；重定位 / 回环为独立模块

### 非目标（明确不做）

- 不自研前端算法（复用 FAST-LIO2 等成熟实现，以适配器模式接入）
- 不做 ROS 1 / 嵌入式非 ROS 部署（核心层保证可移植性即可，不承诺多环境交付）
- 不做真机首跑验收（离线 rosbag 回放为唯一验收口径，真机验证在项目交付后进行）
- 不实现 IMU 预积分因子（FAST-LIO2 内部已做紧耦合，对外只输出位姿约束）
- 轮式 / 腿式里程计暂不接入（模块接口天然可扩展，后续需要时补适配器即可）
- 不实现增量式后端（ISAM2 仅预留接口，初期全图优化）

## 3. 总体架构

### 分层结构

```
┌─────────────────────────────────────────────────────┐
│  ROS 2 集成层（humble）—— 以 ROS 2 生态为底座         │
│  ├─ slam_node: 节点化封装（launch 启动）              │
│  ├─ 订阅: /livox/points /imu /odom → 核心引擎         │
│  ├─ 发布: 位姿/TF/地图 → RViz 原生可视化              │
│  ├─ 参数: ROS 2 param server（等价于 YAML 装配）      │
│  └─ 评测: rosbag 回放（离线验收口径）                 │
├─────────────────────────────────────────────────────┤
│  算法层 slam_core（C++17 静态库，零 ROS 依赖，         │
│  Phase 1 已交付；可独立编译/单测/复用）                │
│  ├─ datatypes: Pose3D / PointCloud / LMR             │
│  ├─ modules: 抽象接口(Odometry/Relocalization/       │
│  │            Backend/GlobalMap) + 生命周期+配置       │
│  ├─ engine: 模块调度器（时间戳驱动、进程内回调装配）    │
│  ├─ backends: GTSAM 因子图后端（里程计因子+回环因子）    │
│  └─ algo: 回环检测（ScanContext 检索 + ICP 验证）      │
├─────────────────────────────────────────────────────┤
│  外部算法接入（两种方式，不改源码）                     │
│  ├─ FAST-LIO2 里程计 → 话题适配器（订阅 odom topic，   │
│  │    包装为 LMR；FAST-LIO2 本身是外部 ROS 节点）       │
│  └─ Open3D 重定位 → 进程内 RelocalizationModule        │
│      （Open3D 是库，直接链接进核心层实现为真模块；      │
│       复用 open3d_loc 的算法经验）                     │
└─────────────────────────────────────────────────────┘
```

### 模块间通信模型（方向修订的关键决策）

- **模块间保持进程内回调装配**（Phase 1 已实现），**不改为 ROS 话题通信**：MOLA 3.1.0 实测已放弃模块间 topic（`mola_msgs` 仅 6 srv、0 msg，全部进程内直连）；话题通信引入序列化开销、消息类型维护、话题管理成本，且破坏即插即用的回调式装配。
- **ROS 2 出现在边缘**：传感器接入、参数、输出（TF/地图/可视化）、评测 —— 即"以 ROS 2 为基础"的体现。
- 未来若需要跨进程/跨机部署（如前端上机载、后端上工控机），再把对应模块改造成 ROS 2 节点，接口不变（模块接口与传输解耦）。

### 适配器策略

### 数据流（闭环 SLAM 主线）

1. FAST-LIO2 节点发布 `odom`（LiDAR+IMU 紧耦合位姿）→ **Odometry 适配器**包装成 LMR 进入核心层
2. **后端**接收 LMR 序列 → 在因子图中添加里程计因子（相对位姿约束）
3. **回环模块**周期性把当前局部点云与全局地图检索匹配（ScanContext 找候选 + Open3D ICP 精配准）→ 发现回环则添加回环因子
4. **后端**优化全部位姿 → 更新**全局地图**模块 → 输出校正后的位姿 / TF / 地图到 ROS 层

### 适配器策略

- FAST-LIO2：不侵入其源码（内部状态管理与 ikd-Tree 耦合深，改造风险高），订阅其 `odom` 输出做话题适配器；未来若需紧耦合，再补一个进程内实现，模块接口不变
- Open3D 重定位：Open3D 是纯库，直接在核心层内实现为真正的 `RelocalizationModule`（复用 open3d_loc 的配准经验），不走话题

## 4. 核心数据表示与模块接口

### 数据表示（对齐 MOLA 的 LMR 思想，精简版）

```cpp
// slam_core/datatypes.hpp
struct Pose3D {
  Eigen::Quaterniond q; Eigen::Vector3d t;
  double timestamp;        // 数据产生时刻（所有模块统一用时间戳驱动）
  std::string frame_id;    // 参考坐标系（如 "map"/"odom"）
  int source_id;           // 产生模块 ID，便于追溯与调试
};

struct LMR {               // Local Map Representation —— 模块间统一交换单元
  Pose3D pose;             // 本局部地图在世界/参考系下的位姿
  PointCloud points;       // 已下采样局部点云（体素滤波后的，控制带宽）
  double map_quality;      // 质量分数（可选，供后端加权）
  std::string frame_id;
};

// 模块间传递的"约束"（后端输入；因子图后端按键时间戳查帧）
enum class ConstraintType { ODOM = 0, LOOP = 1, PRIOR = 2 };
struct RelativeConstraint {  // 里程计因子 / 回环因子的统一载体
  ConstraintType type;       // ODOM / LOOP / PRIOR
  double ts_from, ts_to;     // 两端关键帧时间戳（后端按键查帧）
  Pose3D delta;              // 实测相对位姿（from → to）
  Eigen::Matrix6d info;      // 信息矩阵（不确定性，适配器负责提供）
};
```

### 模块抽象接口（全部为纯虚基类，无 ROS 类型）

```cpp
class Module {                       // 所有模块的公共基类
 public:
  virtual void configure(const YAML::Node& cfg) = 0;
  virtual void start() = 0;
  virtual void stop() = 0;
  virtual std::string name() const = 0;
};

class OdometryModule : public Module {           // 前端：传感器→位姿+LMR
  virtual void feedSensors(const SensorData&) = 0;
  // 输出经回调注册：onLMR(std::function<void(const LMR&)>)
};

class RelocalizationModule : public Module {     // 重定位/回环：查询→约束
  virtual void feedLMR(const LMR&) = 0;          // 维护历史帧数据库
  virtual void query(const LMR&) = 0;            // 触发式查询，发现回环经回调发射
  virtual void updateGlobalMap(const PointCloud&) {}  // 地图式重定位（Phase 2）
  // 约束输出经回调注册：onConstraint(std::function<void(const RelativeConstraint&)>)
};

class BackendModule : public Module {            // 后端：约束→全局位姿
  virtual void addConstraint(const RelativeConstraint&) = 0;
  virtual void optimize() = 0;                   // 引擎触发（批量约束后 / 停止时）
  virtual void setCallback(std::function<void(const Trajectory&)>) = 0;
};

class GlobalMapModule : public Module {          // 全局一致地图维护
  virtual void update(const Trajectory&, const std::vector<LMR>&) = 0;
};
```

### 引擎（Engine）职责

- **注册与装配**：YAML 声明"用哪个前端、哪个后端、哪个重定位模块" → 引擎实例化并接线
- **时间戳驱动调度**：每个模块独立队列，按时间戳消费；传感器乱序 / 丢帧策略明确（按时间戳排序，超阈值丢弃）
- **回调式输出**：模块不直接调用彼此，通过注册回调松耦合 —— 换后端 = 改 YAML 一行

> 接口细化说明（2026-08-07 实现计划阶段定稿）：模块输出全部统一为回调式；重定位模块改为事件驱动查询（`feedLMR` 维护历史帧库 + `query` 触发式检索，发现回环经回调发射约束）；后端增加显式 `optimize()` 触发点（引擎在批量约束后 / 停止时调用）；约束用"两端时间戳 + 相对位姿 delta"表示，因子图后端按键时间戳查帧建图。

### YAML 装配示例（成功标准的体现）

```yaml
engine:
  odometry: fastlio2_adapter        # 或换成别的纯LiDAR实现
  relocalization: open3d_scanmap    # 或换成 scancontext_only
  backend: gtsam_factor_graph       # 或换成 dummy_no_opt（关闭优化对比用）
```

## 5. 后端、回环与可靠性

### 因子图后端（GTSAM，复用而非自研）

- **因子类型**（初期三种）：
  - `BetweenFactor`：里程计约束（相邻 LMR 相对位姿，来自 FAST-LIO2 适配器）
  - `BetweenFactor`：回环约束（当前帧 → 历史帧相对位姿，由重定位模块给出）
  - `PriorFactor`：首帧固定（消解全局自由度）
- **滑窗 vs 全图**：初期全图优化（数据量可控）；预留 ISAM2 增量接口（后续加），后端接口不变只换实现
- **位姿输出**：优化后按时间戳查表输出插值位姿 → 全局地图模块 + ROS TF

### 回环检测（两段式，重定位模块内部）

1. **粗检索**：Scan Context（轻量、无依赖）→ 全局候选帧
2. **精验证**：候选帧附近拼接局部子图 → Open3D ICP/GICP 配准 → 分数阈值通过才生成回环约束
3. **防假回环**：信息矩阵按配准收敛分数加权；时间上拒绝与当前时刻过近的候选（运动学约束）；每个回环约束提交后端前需通过几何一致性检查
4. **触发频率**：按固定里程阈值（如每 10m）触发一次检索，控制计算量

### 全局地图

- 体素网格维护（稀疏点云累加 + 下采样），只保留回环相关帧的局部地图做查询
- 输出：全局点云话题 + 与里程计坐标系对齐的 `map→odom` TF 修正量（先实现直接更新，平滑化后置）

### 错误处理与鲁棒性

- **模块故障隔离**：单个模块异常不拖垮整个引擎 —— 引擎捕获异常 + 超时看门狗，标记模块降级；回环模块挂掉 → 系统退化为纯里程计模式，仍持续输出位姿
- **时间同步**：所有模块以 `timestamp` 为唯一时间基准；ROS 2 集成层透传传感器话题时间戳；乱序 / 丢帧策略明确（见第 4 节）
- **数据记录**：核心层提供原始数据记录器（自定义二进制格式或直接 rosbag2），用于离线回放复现问题

## 6. 实现分期与交付物

### Phase 0 —— MOLA 解剖（3-5 天）

- 编译并跑通 MOLA 的 KITTI demo（WSL 内）
- 精读范围（只读核心，不读全部）：
  - `mola_lib`：LMR 消息定义、位姿 / 时间戳表示
  - 模块接口与装配：`mola_lidar_odometry` 如何声明 / 输出，后端如何接收
  - `mola_gtsam_backend`：因子如何构建、信息矩阵怎么给
  - 模块间 topic 协议（`mola_msgs`）
- 交付物：`docs/mola-architecture-notes.md`（MOLA 设计取舍清单：哪些照搬、哪些改进、哪些明确不用）

### Phase 1 —— 核心库骨架（2-3 周）

- `slam_core` 包：datatypes / module 接口 / engine 调度 / GTSAM 后端 / ScanContext 粗检索
- 用**合成数据测试**（程序生成轨迹 + 模拟回环）驱动开发，保证后端正确性
- 交付：核心库可独立编译（无 ROS），单测通过

### Phase 2 —— ROS 2 节点化集成 + 真实算法接入（2-3 周）

- `slam_node` 包（ROS 2 节点化封装，进程内装配 slam_core 引擎）：
  - `slam_node`：核心节点（launch 启动、param server 配置、订阅传感器话题喂引擎、发布位姿 / TF / 地图）
  - 话题映射可配置（多型号机器人差异收敛到 launch 参数，见方向修订）
- FAST-LIO2 适配器（订阅 odom → LMR）
- Open3D 重定位适配器（复用 open3d_loc 经验，封装为进程内模块）
- 交付：在 `D:\slam\data\bag_ros2` 的 rosbag 上跑通完整闭环流程

### Phase 3 —— 演示与评估（1 周）

- 演示脚本：同一份数据，YAML 一行切换后端 / 回环算法
- 简单 ATE 评估工具（对比真值，或对比 FAST-LIO2 原始轨迹）
- 交付：README + 演示记录 + 架构文档

## 7. 验证策略（贯穿各阶段）

- **核心层单测**：GTSAM 后端用合成回环验证收敛；ScanContext 用真实 bag 片段验证检出率
- **集成层**：rosbag 离线回放为唯一验收口径，每阶段有明确完成标准，未达标不进下一阶段
- **验收口径**：Phase 2 完成 = rosbag 全流程闭环跑通；Phase 3 完成 = 一行配置切换算法演示 + ATE 报告

## 8. 项目结构与命名

- 位置：`D:\slam\zkyd_mola`（独立 git 仓库，与 fast-lio2 同级）
- 包结构：
  - `slam_core`：算法库（datatypes / modules / engine / backends / algo，零 ROS，Phase 1 已交付）
  - `slam_node`：ROS 2 节点化集成（slam_node / launch / param / 话题适配器 / TF / 可视化）
  - `slam_tests`：测试（合成数据单测 + rosbag 集成测试 + 评估工具）
  - `docs`：架构笔记（MOLA 解剖产出）
- 构建：colcon（ROS 层）+ CMake 独立构建（核心层，无 ROS 依赖）
