# slam_core 核心架构

Phase 1 实现概览：模块化 SLAM 编排框架，纯 C++17 核心库（零 ROS/PCL 依赖），
GTSAM 4.2.0 因子图后端 + ScanContext 回环粗检索，YAML 装配。

## 数据流

```
适配器/前端 ──SensorData──▶ Engine.feedSensor
                              │ (try/catch 故障隔离，失败标记 degraded)
                              ▼
                        OdometryModule.feedSensors
                              │ 回调 emitLmr
                              ▼
                        Engine.onLmr（时间戳排序）
                              │ ──▶ processed_lmrs_ / rawTrajectory
                              │ ──▶ BackendModule.addConstraint(ODOM 相对约束)
                              │ ──▶ RelocalizationModule.feedLMR / query
                              │           │ 命中 → emitConstraint(LOOP)
                              │           ▼
                              │     Engine.onConstraint → BackendModule.addConstraint
                              ▼
                        BackendModule.optimize（LM 因子图优化）
                              │ 回调 emitTrajectory（按时间戳升序）
                              ▼
                        Engine.onTrajectory → GlobalMapModule.update
                              │
                              └─▶ result_cb_（外部消费者）

关键语义：
- LMR（Local Map Representation）是模块间的主数据单元：pose + 局部点云 + 质量。
- 引擎是回调的唯一消费者（单槽语义，无需扇出）。
- 里程计相对约束：delta = 当前帧位姿 relativeTo 上一帧（Task 6 定义，this = prev ⊕ delta）。
- 乱序时间戳：Engine 维护 pending 批次排序 + 已处理时间戳集合精确去重
  （迟到帧不丢弃、输出始终按 ts 升序；超出批次的语义见"已知简化"）。
```

## 模块接口一览

接口签名见 `include/slam_core/module.hpp`，四个业务接口均继承 `Module`：

| 接口 | 职责 | 回调（set 后由 protected emit 触发） |
|---|---|---|
| `Module` | 生命周期：`configure(YAML::Node)` / `start()` / `stop()` / `name()` | — |
| `OdometryModule` | 消费 `SensorData`（含可选点云），产出 `LMR` | `setLmrCallback` |
| `RelocalizationModule` | `feedLMR` 入库、`query` 检索、`updateGlobalMap`（默认空）；命中产出 `RelativeConstraint`（LOOP） | `setConstraintCallback` |
| `BackendModule` | `addConstraint` 建图、`optimize` 求解，产出 `Trajectory` | `setTrajectoryCallback` |
| `GlobalMapModule` | `update(trajectory, lmrs)` 维护全局地图 | — |

内置实现（`Engine::ensureBuiltins` 注册，见 `slam_core/src/engine.cpp`）：

- **`gtsam_backend`**（GtsamBackend）：时间戳→key 映射；key 0 自动 1e6·I6 强先验
  消解全局自由度；ODOM/LOOP→BetweenFactor、PRIOR→PriorFactor（信息矩阵对称化防御）；
  **死推算增量初始化**（新 key 以 kf⊕delta 起步，规避全 identity 初值在相同测量下的
  零梯度退化）；`optimize_every_n` 自动优化；Levenberg-Marquardt 求解后按 ts 排序发射。
- **`scancontext_reloc`**（ScanContextReloc）：包装 `ScanContextIndex`（20 环×60 扇区、
  环键相似度按**参与环数归一化**、列移位对齐旋转）；`min_ts_gap` 运动学防假、
  `min_query_interval` 查询节流（默认 0.5s）；命中发射 LOOP 约束
  `delta=identity`、`info=100·score·I6`（Phase 1 近似）。
- **`dummy_odom`**（DummyOdom）：合成数据源——正方形轨迹 + 末尾原地重访帧，
  确定性高斯噪声；场景点云按位置网格关联 5 组 mod-5 方位角删减模式
  （`residue_of` 表，跨模式相似度 ≤0.872 < 阈值 0.90，同模式 1.0）。
- **`dummy_map`**（DummyGlobalMap）：位姿变换累加点云 + 0.2m 体素下采样。

## 新增一个算法模块的步骤

1. 继承对应接口（如 `OdometryModule`），实现 `configure`/`start`/`stop`/`name`/业务方法；
   输出经 protected `emit*` 回调，输入回调用 `set*Callback` 接收。
2. 在 `Engine::ensureBuiltins` 中注册（或外部调用 `Engine::registerModule`，
   如测试中的 `seq_odom`/`flaky_odom`）。
3. 在 YAML 的 `engine:` 段切换模块名，私有配置放入 `modules:` 段。
4. 为模块写合成数据单测 + 端到端验证（参照 `slam_tests/test_engine.cpp`、
   `test_e2e.cpp` 的装配方式与验收口径）。

## 已知简化与后续（Phase 2）

- 回环约束 delta 为身份近似，Phase 2 用 Open3D ICP 精配准替换
  （ScanContext 只负责粗检索候选；ICP 输出相对位姿与信息矩阵后再入图）。
- 引擎按到达序同步处理（`feedSensor`→`onLmr` 同步调用链，无批量窗口概念），
  实时性由 Phase 2 桥接层保证。
- 乱序帧不会被丢弃：按已处理时间戳集合精确去重（仅去重重复时间戳，新时间戳一律处理、
  输出始终按 ts 升序）；ODOM 约束链按到达顺序连接、不回溯重排（见 Minor）。

## 其他已知 Minor（不影响 Phase 1 验收）

- `Engine::last_processed_ts_` 为死代码（排序去重已由 `processed_ts_` 集合承担）。
- `DummyOdom` 配置键 `path: square` 未被读取（行为固定为正方形，键仅为文档性）。
- `DummyOdom::truthTrajectory` 时间戳整体偏 +dt_（e2e 按帧索引比对，无碍）。
- 乱序流下 ODOM 约束按到达顺序连接（`prev_pose_` 跟随到达序；真实里程计不乱序）。
