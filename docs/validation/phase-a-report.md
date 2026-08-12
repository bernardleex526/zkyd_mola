# Phase A 核心正确性验收报告

- 日期：2026-08-12
- 源码：`D:\slam\zkyd_mola`（WSL：`/mnt/d/slam/zkyd_mola`）
- 分支：`feature/phase-a-core-correctness`
- 环境：WSL2 Ubuntu 22.04，GNU C++ 11.4.0，ROS 2 Humble 环境，GTSAM 系统包
- 结论范围：仅 Phase A 纯 C++ 核心

## 九类缺陷闭环

| ID | 原缺陷 | 主要回归测试 | 主要修复位置 |
|---|---|---|---|
| F-01 | 全局地图使用原始 `T_odom_base`，忽略优化轨迹 | `GlobalMapRebuild.UsesOptimizedPoseInsteadOfRawOdometryPose` | `slam_plugins/map_voxel/src/voxel_global_map.cpp`、`slam_engine/src/engine.cpp` |
| F-02 | 地图重复追加历史数据、相同 revision 不幂等、失败会污染快照 | `GlobalMapRebuild.ReplayingSameRevisionIsIdempotent`、`FailedNewRevisionPreservesLastValidSnapshot` | `voxel_global_map.cpp` 的局部构建缓冲和不可变快照交换 |
| F-03 | 乱序帧按到达顺序连接 ODOM；迟到/重复数据污染后端 | `EngineOrdering.BuildsOdometryEdgesFromCommittedTimestampOrder`、`DropsFrameThatArrivesBehindWatermarkWithoutBackendMutation`、`ReorderBuffer.RejectsLateAndDuplicateSourceIdentity` | `slam_engine/src/reorder_buffer.cpp`、`Engine::commitFrames()` |
| F-04 | 未配置生命周期崩溃、失败重配置覆盖有效配置、session 状态残留 | `EngineLifecycle.*`、`EngineConfig.*` | `slam_engine/src/engine.cpp`、`engine_config.cpp` |
| F-05 | double 时间戳充当图身份；约束隐式建点；PRIOR 生成虚假 `from` key | `CoreTypes.UsesFixedWidthIdentifiersAndNanosecondTime`、`GtsamBackendContract.AddKeyframeIsOnlyNodeCreationEntry`、`PriorReferencesOnlyToAndDoesNotCreatePhantomKey` | `slam_core_api/include/zkyd_mola/core/types.hpp`、`slam_plugins/backend_gtsam/src/gtsam_backend.cpp` |
| F-06 | NaN、非归一化四元数、非对称/非正定矩阵进入图 | `Validation.*`、`GtsamBackendContract.RejectsInvalidReferencesAndMeasurements` | `slam_core_api/src/validation.cpp`、`gtsam_backend.cpp` |
| F-07 | ScanContext 直接生成 identity LOOP，缺少几何验证 | `LoopPipeline.ScanContextProducesCandidateRatherThanConstraint`、`SubmitsLoopOnlyAfterVerifiedRegistration`、`RejectsUnconvergedOrInvalidRegistration` | `slam_plugins/detector_scancontext/`、`Engine::processLoopQuery()` |
| F-08 | 插件异常无归属或破坏整条链；后端/地图访问上下文不隔离 | `FailureIsolation.DetectorExceptionDegradesLoopPathOnly`、`BackendExceptionMovesEngineToError`、`GlobalMapExceptionKeepsLatestTrajectory`、`BackendAndMapUseDedicatedExecutionContexts`、`GlobalMapRebuild.RealBackendAndMapRunThroughEngineWorkers` | `slam_engine/src/engine.cpp`、`metrics.hpp` |
| F-09 | 非关键查询无背压；插件超时阻塞控制路径 | `FailureIsolation.BoundedQueueRefusesPushWhenFull`、`FullLoopQueueDropsQueryButKeepsKeyframeChain`、`DeadlineErrorNamesPluginInstanceAndOperation`、`BackendDeadlineDoesNotBlockFeedOrDestruction`、`GlobalMapDeadlinePreservesTrajectoryAndDoesNotBlock` | `bounded_queue.hpp`、backend/map/loop worker 和 future deadline 逻辑 |

迁移旧 ScanContext 测试时，`LoopPipeline.ScanContextIsInvariantToSectorAlignedYaw` 先复现了 sector 浮点边界不稳定（分数恰为 0.9）；修复为容差 `floor` + 环绕取模后通过。旧的“Reloc 直接发 identity LOOP”断言与新契约冲突，未迁移。

## TDD 与提交记录

每个 Task 均先运行缺失接口或缺陷行为测试确认红灯，再做最小实现和全量回归。Phase A 独立提交：

- `3c116cd` `build: establish modular core targets`
- `8f5ab72` `feat: define stable slam core contracts`
- `877e485` `fix: enforce transactional engine lifecycle`
- `6579c00` `fix: order keyframes before building odometry edges`
- `4f8a524` `fix: make gtsam graph keyframe driven`
- `f101056` `fix: rebuild maps from optimized trajectory revisions`
- `78706eb` `feat: add verified loop pipeline and bounded isolation`
- Task 8 最终迁移/文档提交见本报告所在提交。

初始旧实现基线为 20/20；旧 `slam_core/` 删除后，最终新契约测试为 58 项。

## Fresh Release、严格告警与测试

执行命令：

```bash
source /opt/ros/humble/setup.bash
cmake -S /mnt/d/slam/zkyd_mola \
  -B /home/bernardx526/zkyd_mola_ws/build/core-release-final3 \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_CXX_FLAGS='-Wall -Wextra -Wpedantic -Werror'
cmake --build /home/bernardx526/zkyd_mola_ws/build/core-release-final3 -j2
ctest --test-dir /home/bernardx526/zkyd_mola_ws/build/core-release-final3 \
  --output-on-failure
```

实际结果：configure/build 退出码 0；`58/58` 通过；`0 failed`；严格告警未产生编译失败。

## Fresh UBSan

执行命令：

```bash
source /opt/ros/humble/setup.bash
cmake -S /mnt/d/slam/zkyd_mola \
  -B /home/bernardx526/zkyd_mola_ws/build/core-ubsan-final3 \
  -DCMAKE_BUILD_TYPE=Debug \
  -DCMAKE_CXX_FLAGS='-fsanitize=undefined -fno-omit-frame-pointer' \
  -DCMAKE_EXE_LINKER_FLAGS='-fsanitize=undefined'
cmake --build /home/bernardx526/zkyd_mola_ws/build/core-ubsan-final3 -j2
UBSAN_OPTIONS=halt_on_error=1:print_stacktrace=1 \
  ctest --test-dir /home/bernardx526/zkyd_mola_ws/build/core-ubsan-final3 \
  --output-on-failure
```

实际结果：configure/build 退出码 0；`58/58` 通过；无 UBSan 报告。

## 独立构建与依赖边界

`slam_core_api` 和 `slam_engine` 分别在 fresh 目录独立 configure/build，退出码均为 0。对这两个目录扫描 `rclcpp|sensor_msgs|nav_msgs|geometry_msgs|tf2|pluginlib|open3d|pcl`，结果为 `CORE_DEPENDENCY_BOUNDARY_CLEAN`。删除旧实现后扫描 `#include "slam_core/` 和 `add_subdirectory(slam_core)`，结果为 `NO_LEGACY_CORE_REFERENCES`。

## ASan 状态

本次 **未执行 ASan**，因此不声称 ASan 通过。当前 GTSAM/Eigen 来自未与本项目共同启用 ASan 的系统预编译包，跨依赖边界的 allocator 覆盖并不完整；后续若把 ASan 作为门槛，应在受控依赖构建中统一 sanitizer 选项并单独记录结果。Phase A 既定门槛采用 Release/`-Werror`/UBSan。

## 未完成项与进入下一阶段条件

Phase A 不包含动态 pluginlib、Open3D、ROS 2、FAST-LIO2、TF、OccupancyGrid 发布、地图保存、rosbag 或 Nav2。下一步应按 Phase B 计划实现“配置切换 + 重启加载”的动态插件机制；完成插件发现、manifest/schema、错误矩阵和依赖隔离验收后，才能进入 Phase C。
