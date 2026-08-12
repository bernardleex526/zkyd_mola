# zkyd_mola

面向 X30 + MID360、M20 腿轮机器人探索方案的模块化 SLAM/导航系统。架构借鉴 MOLA 的解耦思想，但代码、接口和调度器均在本仓库独立实现。

当前状态：**Phase A（核心正确性）已完成并通过验收**。纯 C++ 核心已经具备稳定数据契约、事务生命周期、水位线乱序处理、GTSAM 后端、ScanContext 候选检测、优化轨迹驱动的体素地图，以及有界队列和故障隔离。验收证据见 [`docs/validation/phase-a-report.md`](docs/validation/phase-a-report.md)。

尚未完成的范围：Phase B 动态 pluginlib 加载，Phase C `slam_node`、FAST-LIO2/Open3D、TF/地图发布与 rosbag，Phase D Nav2 与导航仿真，Phase E 系统总验收。这里的 Phase A 通过不等于完整机器人系统已经可用。

## 目录

- `slam_core_api/`：纯 C++17 值类型、校验、状态和五类算法插件接口。
- `slam_engine/`：生命周期、乱序缓冲、专用 worker、有界队列和图/地图编排。
- `slam_plugins/backend_gtsam/`：以 `KeyframeId` 建图的 GTSAM 后端。
- `slam_plugins/detector_scancontext/`：只输出候选、不直接生成约束的 ScanContext 检测器。
- `slam_plugins/map_voxel/`：按优化轨迹幂等全量重建的体素地图。
- `slam_tests/`：58 项核心契约、回归、闭环和故障注入测试。
- `docs/core-api.md`：核心 API 与线程/生命周期约束。
- `docs/superpowers/`：完整系统设计及 Phase A–E 实施计划。

## WSL 构建与测试

源码唯一位置为 `D:\slam\zkyd_mola`，WSL 中对应 `/mnt/d/slam/zkyd_mola`。构建产物应放在 WSL ext4，而不是源码树。

```bash
source /opt/ros/humble/setup.bash
cmake -S /mnt/d/slam/zkyd_mola \
  -B /home/bernardx526/zkyd_mola_ws/build/core-release \
  -DCMAKE_BUILD_TYPE=Release
cmake --build /home/bernardx526/zkyd_mola_ws/build/core-release -j2
ctest --test-dir /home/bernardx526/zkyd_mola_ws/build/core-release \
  --output-on-failure
```

依赖：CMake 3.16+、C++17、Eigen3、yaml-cpp、GTSAM、GoogleTest（由 CMake FetchContent 获取）。核心 API 和 Engine 不依赖 ROS、PCL、Open3D 或 pluginlib。

## 核心保证

- 图身份使用 `uint64_t KeyframeId`，时间使用 `int64_t TimestampNs`；禁止以 `double timestamp` 作为图 key。
- ODOM 边只连接按来源时间提交后的相邻关键帧；迟到和重复帧在修改后端前被拒绝。
- GTSAM 节点只能由 `addKeyframe()` 创建；PRIOR 只引用 `to`，不会产生虚假节点。
- 全局地图严格使用优化后的 `T_map_base`，相同 revision 重放幂等，失败重建保留旧快照。
- ScanContext 只生成候选；只有几何配准结果通过收敛、fitness、overlap 和信息矩阵检查后才提交 LOOP。
- 后端、地图和非关键回环路径使用隔离的串行执行域；回环队列满时只丢查询，不丢关键帧主链。
- 插件异常统一转换为带实例名和 operation 的 `Status`；后端失败进入 Error，检测/配准失败降级，地图失败保留轨迹。

算法切换的最终形式是“修改配置 + 重启加载”，不支持运行中热切换；动态加载机制属于 Phase B。
