# zkyd_mola 核心 API

本文描述 Phase A 已实现并由测试固定的纯 C++ 契约。ROS 消息、pluginlib、Open3D 和 Nav2 类型不得进入该 API。

## 值类型与身份

- `KeyframeId = std::uint64_t`：session 内唯一的图节点身份。
- `RevisionId = std::uint64_t`：成功优化/地图快照的单调 revision。
- `TimestampNs = std::int64_t`：来源时间，仅用于同步和排序，不作为图 key。
- `Pose3D`：只含归一化四元数 `q` 和平移 `t`，不混入时间、frame 或 source metadata。
- `LocalMapFrame`：关键帧 id、来源时间、三个 frame 名、原始 `T_odom_base`、局部点云、协方差和质量。
- `RelativeConstraint`：`Odometry`、`Loop` 或 `Prior`，端点以 `KeyframeId` 表达。
- `TrajectoryRevision`：`std::map<KeyframeId, Pose3D>`，位姿语义为 `T_map_base`。
- `MapRevision`：不可变 revision、`map` frame 和点云。

所有 6×6 covariance/information 统一采用 `[rx, ry, rz, tx, ty, tz]` 顺序。跨模块前必须通过有限值、对称性和半正定/正定校验；核心不会静默归一化非法四元数或修补非法矩阵。

## 状态与错误

`Status` 包含：

- `ErrorCode code`
- `module_instance`
- `operation`
- `message`

`Result<T>::ok()` 只有在 `Status == Ok` 且 value 存在时才为 true。插件抛出的标准或未知异常都在 Engine 边界转换为结构化错误，不穿透公共 API。

## 插件接口

五类同步接口位于 `zkyd_mola/core/plugin.hpp`：

- `LoopDetectorPlugin`：保存帧并输出 `LoopCandidate`。
- `RegistrationPlugin`：把当前帧、候选子图和初值转换为 `RegistrationResult`。
- `BackendPlugin`：添加关键帧/约束并输出 `TrajectoryRevision`。
- `GlobalMapPlugin`：用关键帧集合和优化轨迹生成 `MapRevision`。
- `MapProjectionPlugin`：把 3D 地图投影为 `OccupancyGrid2D`。

每个插件实现 `apiVersion/configure/resetSession/start/stop/health`。Phase A 通过直接注入 `shared_ptr` 装配；pluginlib manifest 和“配置切换 + 重启加载”由 Phase B 实现。

## Engine 生命周期

```text
Created --configure--> Inactive --activate--> Active
Active --deactivate--> Inactive --finalize--> Finalized
```

- `configure()` 在候选插件集合上完成非空、API 和参数检查；全部成功后才替换当前配置。
- `activate()` 清空 session、依次 reset/start 插件，再启动 backend、map 和 loop worker。
- `feed()` 校验输入并交给水位线重排缓冲。
- `flush()` 按时间提交剩余帧，等待非关键回环任务，并串行提交已验证 LOOP。
- `optimizeAndRebuild()` 在 backend worker 优化，再在 map worker 重建；只消费递增 trajectory revision。
- `deactivate()` 先 flush，停止 worker，再按逆依赖顺序停止插件。

错误生命周期调用返回 `InvalidState`，不得解引用未配置插件。

## 排序与图约束

重排键为 `(timestamp_ns, keyframe_id)`，水位线为 `max_seen - max_lateness`。重复 id、重复来源时间和已越过水位线的帧在进入后端前被拒绝。ODOM 只连接“上一个已提交 keyframe → 当前已提交 keyframe”。

GTSAM 后端使用 `gtsam::Symbol('x', keyframe_id)`。`addKeyframe()` 是唯一节点创建入口；首节点的 gauge prior 与外部 PRIOR 分开计数。PRIOR 忽略 `from` 并只验证 `to`；ODOM/LOOP 要求两个已知且不同的端点。

## 并发、背压与超时

- BackendPlugin 数据操作固定在单个 backend worker。
- GlobalMapPlugin 重建固定在单个 map worker。
- 检测和配准位于非关键 loop worker；其总在途数受 `loop_queue_capacity` 限制。
- 回环队列满时增加 `loop_query_dropped`，关键帧和 ODOM 主链继续。
- 检测、配准、后端和地图调用都使用 future `wait_for` deadline。超时调用不会被强杀；Engine 将其标为不可恢复 Timeout，关闭相应队列，并避免与仍在运行的插件调用并发 stop。专用 worker 超过停止期限时会释放 Engine 控制路径，进程重启是永久阻塞插件的恢复边界。

故障策略：检测/配准异常为 Degraded；Backend 异常使 Engine 进入 Error；GlobalMap 异常保留最新轨迹和上一有效地图 revision。

## Phase A 边界

Phase A 没有实现 ROS 2 `slam_node`、FAST-LIO2 adapter、Open3D registration、OccupancyGrid 发布、TF、地图保存、pluginlib 动态加载、Nav2 或 rosbag 验收。这些分别属于 Phase B–E，不能从核心单元测试结果推断为已完成。
