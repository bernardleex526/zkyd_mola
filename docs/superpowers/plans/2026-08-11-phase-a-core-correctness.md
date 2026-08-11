# Phase A：核心正确性实施计划

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task.

**Goal:** 把现有原型迁移为稳定的纯 C++ 核心契约，修复已确认的全部 P 级正确性问题，并以回归测试证明乱序、后端、地图、生命周期和故障处理行为。

**Architecture:** 新建 `slam_core_api` 保存不含 ROS 的值类型、错误模型和同步插件接口；新建 `slam_engine` 负责状态机、重排水位线、队列与编排；GTSAM、ScanContext 和体素地图先作为可直接注入的实现构建，Phase B 再增加 pluginlib 动态加载层。旧 `slam_core` 只在迁移期间保留，Phase A 结束时删除，避免两套契约并存。

**Tech Stack:** C++17、CMake 3.16、Eigen3、yaml-cpp、GTSAM 4.2、GoogleTest、WSL2 Ubuntu 22.04、UBSan。

**Design source:** `docs/superpowers/specs/2026-08-11-zkyd-mola-complete-system-design.md`

## 全局执行约束

- 所有源码编辑都发生在 `D:\slam\zkyd_mola`，WSL 路径为 `/mnt/d/slam/zkyd_mola`。
- 构建产物只写入 `/home/bernardx526/zkyd_mola_ws/build/core-*`，不得写回源码树。
- 每个任务严格执行：先写失败测试、运行确认失败、最小实现、运行确认通过、提交。
- `slam_core_api` 和 `slam_engine` 禁止 include ROS、PCL、Open3D、pluginlib 头文件。
- 任何输入错误返回 `Status`，不得把配置异常或插件异常泄漏到 Engine 公共 API。
- 6×6 covariance/information 顺序固定为 `[rx, ry, rz, tx, ty, tz]`。

---

### Task 1：建立新 target 与可迁移测试骨架

**Files:**

- Modify: `CMakeLists.txt`
- Create: `slam_core_api/CMakeLists.txt`
- Create: `slam_core_api/package.xml`
- Create: `slam_engine/CMakeLists.txt`
- Create: `slam_engine/package.xml`
- Create: `slam_tests/test_fakes.hpp`
- Modify: `slam_tests/CMakeLists.txt`

- [ ] **Step 1: 记录未修改基线**

```bash
source /opt/ros/humble/setup.bash
cmake -S /mnt/d/slam/zkyd_mola -B /home/bernardx526/zkyd_mola_ws/build/core-baseline -DCMAKE_BUILD_TYPE=Release
cmake --build /home/bernardx526/zkyd_mola_ws/build/core-baseline -j2
ctest --test-dir /home/bernardx526/zkyd_mola_ws/build/core-baseline --output-on-failure
```

Expected: 现有 20 个测试全部通过；把数量和命令记入提交说明，不以旧测试通过替代后续新回归测试。

- [ ] **Step 2: 添加两个 target 和共享 fake**

根 `CMakeLists.txt` 的构建顺序固定为：

```cmake
add_subdirectory(slam_core_api)
add_subdirectory(slam_engine)
add_subdirectory(slam_plugins/backend_gtsam)
add_subdirectory(slam_plugins/detector_scancontext)
add_subdirectory(slam_plugins/map_voxel)
add_subdirectory(slam_tests)
```

`test_fakes.hpp` 提供 `FakeLoopDetector`、`FakeRegistration`、`FakeBackend`、`FakeGlobalMap`，每个 fake 支持注入返回值、抛异常、阻塞和调用计数。fake 只用于测试，不安装。

- [ ] **Step 3: 验证 target 可独立配置**

```bash
cmake -S /mnt/d/slam/zkyd_mola/slam_core_api -B /home/bernardx526/zkyd_mola_ws/build/core-api-smoke -DCMAKE_BUILD_TYPE=Release
cmake --build /home/bernardx526/zkyd_mola_ws/build/core-api-smoke -j2
cmake -S /mnt/d/slam/zkyd_mola -B /home/bernardx526/zkyd_mola_ws/build/core-a -DCMAKE_BUILD_TYPE=Release
cmake --build /home/bernardx526/zkyd_mola_ws/build/core-a -j2
```

Expected: 两次构建均成功，`slam_core_api` 不通过传递依赖获得 GTSAM。

- [ ] **Step 4: 提交**

```bash
cd /mnt/d/slam/zkyd_mola
git add CMakeLists.txt slam_core_api slam_engine slam_tests/CMakeLists.txt slam_tests/test_fakes.hpp
git commit -m "build: establish modular core targets"
```

---

### Task 2：实现稳定数据、状态和参数契约

**Files:**

- Create: `slam_core_api/include/zkyd_mola/core/types.hpp`
- Create: `slam_core_api/include/zkyd_mola/core/status.hpp`
- Create: `slam_core_api/include/zkyd_mola/core/parameters.hpp`
- Create: `slam_core_api/include/zkyd_mola/core/plugin.hpp`
- Create: `slam_core_api/src/types.cpp`
- Create: `slam_core_api/src/validation.cpp`
- Create: `slam_tests/test_core_types.cpp`
- Create: `slam_tests/test_validation.cpp`

- [ ] **Step 1: 先写类型和校验失败测试**

覆盖以下断言：

```cpp
static_assert(std::is_same_v<KeyframeId, std::uint64_t>);
static_assert(std::is_same_v<TimestampNs, std::int64_t>);
EXPECT_EQ(validatePose(Pose3D{}).code, ErrorCode::Ok);
EXPECT_EQ(validatePose(poseWithNaN()).code, ErrorCode::InvalidData);
EXPECT_EQ(validateInformation(nonSymmetricMatrix()).code, ErrorCode::InvalidData);
EXPECT_EQ(validateInformation(nonPositiveDefiniteMatrix()).code, ErrorCode::InvalidData);
```

同时验证 `Result<T>::ok()` 只有在 `status.code == Ok` 且 `value` 存在时为真，错误结果不得携带值。

- [ ] **Step 2: 运行新测试并确认编译失败**

```bash
cmake --build /home/bernardx526/zkyd_mola_ws/build/core-a -j2
```

Expected: 因新头文件和类型尚不存在而失败。

- [ ] **Step 3: 实现设计规格中的完整契约**

必须实现：`KeyframeId`、`RevisionId`、`TimestampNs`、`Pose3D`、`PointXYZI`、`PointCloud`、`OdometryEstimate`、`LocalMapFrame`、`RelativeConstraint`、`TrajectoryRevision`、`MapRevision`、`OccupancyGrid2D`、`LoopCandidate`、`LocalSubmap`、`RegistrationResult`、`Status`、`Result<T>`、`ModuleHealth`、`ParameterMap` 以及五类纯 C++ 算法插件接口。

`Pose3D` 不再携带时间戳、frame id 或 source id；这些元数据只存在于所属消息。`validateInformation()` 使用 `Eigen::LLT` 验证有限、对称和正定，容差为 `1e-9`。四元数范数偏离 1 超过 `1e-6` 时拒绝，不静默归一化。

- [ ] **Step 4: 运行类型测试**

```bash
cmake --build /home/bernardx526/zkyd_mola_ws/build/core-a -j2
ctest --test-dir /home/bernardx526/zkyd_mola_ws/build/core-a -R "CoreTypes|Validation" --output-on-failure
```

Expected: 新测试全部通过。

- [ ] **Step 5: 提交**

```bash
git add slam_core_api slam_tests/test_core_types.cpp slam_tests/test_validation.cpp slam_tests/CMakeLists.txt
git commit -m "feat: define stable slam core contracts"
```

---

### Task 3：实现事务配置和严格生命周期

**Files:**

- Create: `slam_engine/include/zkyd_mola/engine/engine.hpp`
- Create: `slam_engine/include/zkyd_mola/engine/engine_config.hpp`
- Create: `slam_engine/include/zkyd_mola/engine/session_state.hpp`
- Create: `slam_engine/src/engine.cpp`
- Create: `slam_engine/src/engine_config.cpp`
- Create: `slam_tests/test_engine_lifecycle.cpp`
- Create: `slam_tests/test_engine_config.cpp`

- [ ] **Step 1: 写错误生命周期和事务性回归测试**

测试状态转换：

```text
Created --configure(valid)--> Inactive --activate--> Active
Active --deactivate--> Inactive --finalize--> Finalized
```

逐项断言：未配置调用 `activate/feed/deactivate` 返回 `InvalidState`；坏 YAML、缺插件、错误参数类型和非法数值返回 `InvalidConfig`；一次失败的重新配置不替换此前有效配置；第二个 session 的回环索引、地图、revision、计数和 degraded 状态均为初值。

- [ ] **Step 2: 运行并确认失败**

```bash
cmake --build /home/bernardx526/zkyd_mola_ws/build/core-a -j2
ctest --test-dir /home/bernardx526/zkyd_mola_ws/build/core-a -R "EngineLifecycle|EngineConfig" --output-on-failure
```

Expected: 新 API 尚未实现导致失败。

- [ ] **Step 3: 实现状态机和两阶段配置提交**

`Engine::configure(const EngineConfig&, PluginSet)` 先在局部对象完成所有非空检查、API 版本检查和 `configure()` 调用；全部成功后才交换到成员。`activate()` 的顺序固定为：清空 session → 各插件 `resetSession()` → 各插件 `start()` → 状态设为 Active。`deactivate()` 先 flush，再按逆依赖顺序 stop，并汇总首个错误。

任何插件抛出的 `std::exception` 和未知异常都转换为带 `module_instance`、`operation` 的 `Status`。析构函数只做 noexcept 清理，不代替显式生命周期验证。

- [ ] **Step 4: 运行回归测试**

```bash
cmake --build /home/bernardx526/zkyd_mola_ws/build/core-a -j2
ctest --test-dir /home/bernardx526/zkyd_mola_ws/build/core-a -R "EngineLifecycle|EngineConfig" --output-on-failure
```

Expected: 全部通过，原先 `start()` 前空指针崩溃复现用例转为 `InvalidState`。

- [ ] **Step 5: 提交**

```bash
git add slam_engine slam_tests/test_engine_lifecycle.cpp slam_tests/test_engine_config.cpp slam_tests/CMakeLists.txt
git commit -m "fix: enforce transactional engine lifecycle"
```

---

### Task 4：实现水位线重排并修复到达顺序 ODOM 链

**Files:**

- Create: `slam_engine/include/zkyd_mola/engine/reorder_buffer.hpp`
- Create: `slam_engine/src/reorder_buffer.cpp`
- Create: `slam_tests/test_reorder_buffer.cpp`
- Create: `slam_tests/test_engine_ordering.cpp`
- Modify: `slam_engine/src/engine.cpp`

- [ ] **Step 1: 写确定性的乱序测试**

配置 `max_lateness_ns = 3'000'000'000`，依次喂入时间戳纳秒值 `100'000'000`、`3'000'000'000`、`2'000'000'000`、`1'500'000'000`，最后显式 `flush()`。期望提交序列为 0.1、1.5、2.0、3.0 秒，ODOM 边只能为：

```text
k(0.1) -> k(1.5)
k(1.5) -> k(2.0)
k(2.0) -> k(3.0)
```

另写迟到测试：水位线已越过 1.0 秒后再收到 0.5 秒帧，返回 `InvalidData`，`late_frame_dropped == 1`，后端不增加 keyframe 或边。

- [ ] **Step 2: 运行并确认旧实现产生错误边**

```bash
cmake --build /home/bernardx526/zkyd_mola_ws/build/core-a -j2
ctest --test-dir /home/bernardx526/zkyd_mola_ws/build/core-a -R "ReorderBuffer|EngineOrdering" --output-on-failure
```

Expected: 测试失败；这正是旧实现“先处理 3.0，再排序展示”的缺陷。

- [ ] **Step 3: 实现水位线算法**

缓冲容器使用以 `(timestamp_ns, keyframe_id)` 排序的 `std::map`。保存 `max_seen_timestamp_ns` 和 `last_committed_timestamp_ns`。`push()` 拒绝重复 keyframe id、重复来源时间戳及小于等于最后提交时间的帧；`drainReady()` 仅提交不大于 `max_seen - max_lateness` 的帧；`flush()` 升序提交所有剩余帧。

Engine 只在提交回调中调用 `backend.addKeyframe()` 并连接“上一个已提交 keyframe → 当前 keyframe”，绝不在原始到达回调中建边。

- [ ] **Step 4: 运行排序和生命周期测试**

```bash
cmake --build /home/bernardx526/zkyd_mola_ws/build/core-a -j2
ctest --test-dir /home/bernardx526/zkyd_mola_ws/build/core-a -R "ReorderBuffer|EngineOrdering|EngineLifecycle" --output-on-failure
```

- [ ] **Step 5: 提交**

```bash
git add slam_engine slam_tests/test_reorder_buffer.cpp slam_tests/test_engine_ordering.cpp slam_tests/CMakeLists.txt
git commit -m "fix: order keyframes before building odometry edges"
```

---

### Task 5：重写 GTSAM 后端的 key、PRIOR 和 revision 语义

**Files:**

- Create: `slam_plugins/backend_gtsam/CMakeLists.txt`
- Create: `slam_plugins/backend_gtsam/include/zkyd_mola/backend_gtsam/gtsam_backend.hpp`
- Create: `slam_plugins/backend_gtsam/src/gtsam_backend.cpp`
- Create: `slam_tests/test_gtsam_backend_contract.cpp`
- Create: `slam_tests/test_gtsam_loop_closure.cpp`

- [ ] **Step 1: 写后端契约失败测试**

必须覆盖：

- `addKeyframe()` 是唯一创建节点的入口；
- PRIOR 只引用 `to`，添加一个 keyframe 和一个 PRIOR 后 `keyCount()==1`；
- 未知 key、`from == to`、NaN、非对称和非正定信息矩阵被拒绝；
- gauge prior 只创建一次且不计入外部约束数；
- 连续两次成功优化返回 revision 1、2；
- 输出 map 以 `KeyframeId` 为键，不使用 double 时间戳。

- [ ] **Step 2: 运行并确认失败**

```bash
cmake --build /home/bernardx526/zkyd_mola_ws/build/core-a -j2
ctest --test-dir /home/bernardx526/zkyd_mola_ws/build/core-a -R "GtsamBackendContract|GtsamLoopClosure" --output-on-failure
```

- [ ] **Step 3: 实现后端**

使用 `gtsam::Symbol('x', keyframe_id)` 作为图 key。`addKeyframe()` 将 `T_odom_base` 作为初值，首 keyframe 添加独立 gauge prior。`addConstraint(PRIOR)` 忽略 `from` 字段并只检查 `to` 已知；ODOM/LOOP 必须检查两端已知且不同。矩阵经过 core validation 后才构造 Gaussian Information。

GTSAM 的 graph、values 和优化器只允许从 Backend 实例的串行调用上下文访问；单元测试以线程检查器验证并发调用返回 `InvalidState`，不得产生数据竞争。

- [ ] **Step 4: 运行后端与闭环测试**

```bash
cmake --build /home/bernardx526/zkyd_mola_ws/build/core-a -j2
ctest --test-dir /home/bernardx526/zkyd_mola_ws/build/core-a -R "GtsamBackendContract|GtsamLoopClosure" --output-on-failure
```

Expected: PRIOR 虚假节点探针从 2 个 key 降为 1 个；合成圆环优化后闭合误差小于 0.1m。

- [ ] **Step 5: 提交**

```bash
git add slam_plugins/backend_gtsam slam_tests/test_gtsam_backend_contract.cpp slam_tests/test_gtsam_loop_closure.cpp slam_tests/CMakeLists.txt
git commit -m "fix: make gtsam graph keyframe driven"
```

---

### Task 6：用优化轨迹幂等重建全局地图

**Files:**

- Create: `slam_plugins/map_voxel/CMakeLists.txt`
- Create: `slam_plugins/map_voxel/include/zkyd_mola/map_voxel/voxel_global_map.hpp`
- Create: `slam_plugins/map_voxel/src/voxel_global_map.cpp`
- Create: `slam_tests/test_global_map_rebuild.cpp`
- Modify: `slam_engine/src/engine.cpp`

- [ ] **Step 1: 写两条关键回归测试**

第一条构造一个局部点 `(0,0,0)`，LMR 原始 `T_odom_base.x=1`，优化 `T_map_base.x=100`，`T_base_cloud` 为 identity；期望地图点 x 为 100。第二条对同一 `TrajectoryRevision` 调用两次 `rebuild()`，期望点数、逐点内容和 revision 完全相等。

再覆盖：缺少任一 keyframe 优化位姿时返回 `InvalidData`；新 revision 构建失败时 `snapshot()` 仍返回上一个有效地图。

- [ ] **Step 2: 运行并确认旧行为失败**

```bash
cmake --build /home/bernardx526/zkyd_mola_ws/build/core-a -j2
ctest --test-dir /home/bernardx526/zkyd_mola_ws/build/core-a -R GlobalMapRebuild --output-on-failure
```

Expected: 旧逻辑得到 x=1，且重复更新会追加历史点。

- [ ] **Step 3: 实现全量构建和原子快照**

每次在局部 `PointCloud build_buffer` 中按 `T_map_base * T_base_cloud * point` 变换，再执行固定叶长体素滤波。成功后以互斥锁保护单次交换 `std::shared_ptr<const MapRevision>`；不得在公开快照上原地追加。

Engine 只接受比当前大的 trajectory revision，并为每个成功优化触发一次地图 rebuild；相同 revision 重放只返回已有快照。

- [ ] **Step 4: 运行地图、后端和 E2E 测试**

```bash
cmake --build /home/bernardx526/zkyd_mola_ws/build/core-a -j2
ctest --test-dir /home/bernardx526/zkyd_mola_ws/build/core-a -R "GlobalMapRebuild|Gtsam|CoreE2E" --output-on-failure
```

- [ ] **Step 5: 提交**

```bash
git add slam_plugins/map_voxel slam_engine/src/engine.cpp slam_tests/test_global_map_rebuild.cpp slam_tests/CMakeLists.txt
git commit -m "fix: rebuild maps from optimized trajectory revisions"
```

---

### Task 7：建立候选—配准—约束链与有界故障隔离

**Files:**

- Create: `slam_plugins/detector_scancontext/CMakeLists.txt`
- Create: `slam_plugins/detector_scancontext/include/zkyd_mola/detector_scancontext/scan_context_detector.hpp`
- Create: `slam_plugins/detector_scancontext/src/scan_context_detector.cpp`
- Create: `slam_engine/include/zkyd_mola/engine/bounded_queue.hpp`
- Create: `slam_engine/include/zkyd_mola/engine/metrics.hpp`
- Create: `slam_tests/test_loop_pipeline.cpp`
- Create: `slam_tests/test_failure_isolation.cpp`
- Modify: `slam_engine/src/engine.cpp`

- [ ] **Step 1: 写回环和故障行为测试**

ScanContext 只能输出 `LoopCandidate`，不得直接输出 identity 约束。只有 fake registration 返回 `converged=true`、fitness/overlap 达标、矩阵有效时，Engine 才提交 LOOP。检测或配准异常后 health 为 Degraded，ODOM 主链继续；Backend 异常后 Engine 为 Error；GlobalMap 异常保留最后轨迹。

使用容量 1 的检测队列制造溢出，断言 `loop_query_dropped==1` 且 keyframe 主链没有丢失。使用 20ms deadline 和 100ms fake 延迟制造超时，断言错误归属到具体插件实例和 operation。

- [ ] **Step 2: 运行并确认失败**

```bash
cmake --build /home/bernardx526/zkyd_mola_ws/build/core-a -j2
ctest --test-dir /home/bernardx526/zkyd_mola_ws/build/core-a -R "LoopPipeline|FailureIsolation" --output-on-failure
```

- [ ] **Step 3: 实现最小有界执行链**

主线程只负责重排和关键帧入队。检测、配准、后端、地图各有容量配置和 stop token；后端为单 worker。Phase A 的 timeout 通过 `std::future::wait_for` 标记不可恢复，不尝试强杀永久阻塞线程；deactivate 在截止时间内 join，超时返回 `Timeout` 并要求进程重启。

- [ ] **Step 4: 运行所有 core 测试**

```bash
cmake --build /home/bernardx526/zkyd_mola_ws/build/core-a -j2
ctest --test-dir /home/bernardx526/zkyd_mola_ws/build/core-a --output-on-failure
```

- [ ] **Step 5: 提交**

```bash
git add slam_plugins/detector_scancontext slam_engine slam_tests/test_loop_pipeline.cpp slam_tests/test_failure_isolation.cpp slam_tests/CMakeLists.txt
git commit -m "feat: add verified loop pipeline and bounded isolation"
```

---

### Task 8：删除旧契约并完成 Phase A 验收

**Files:**

- Delete: `slam_core/`
- Delete: `slam_tests/test_datatypes.cpp`
- Delete: `slam_tests/test_modules.cpp`
- Delete: `slam_tests/test_engine.cpp`
- Delete: `slam_tests/test_gtsam_backend.cpp`
- Delete: `slam_tests/test_scan_context.cpp`
- Delete: `slam_tests/test_reloc_scancontext.cpp`
- Delete: `slam_tests/test_e2e.cpp`
- Modify: `README.md`
- Create: `docs/core-api.md`
- Create: `docs/validation/phase-a-report.md`

- [ ] **Step 1: 迁移仍有价值的旧断言后删除重复实现**

逐条对照旧 20 个测试，只有已经在新测试中具有等价或更强断言的文件才能删除。根 CMake 不再引用 `slam_core`，`rg '#include "slam_core/'` 必须无结果。

- [ ] **Step 2: Release 与严格告警构建**

```bash
cmake -S /mnt/d/slam/zkyd_mola -B /home/bernardx526/zkyd_mola_ws/build/core-release -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_FLAGS="-Wall -Wextra -Wpedantic -Werror"
cmake --build /home/bernardx526/zkyd_mola_ws/build/core-release -j2
ctest --test-dir /home/bernardx526/zkyd_mola_ws/build/core-release --output-on-failure
```

Expected: 零告警、全部测试通过。

- [ ] **Step 3: UBSan 构建**

```bash
cmake -S /mnt/d/slam/zkyd_mola -B /home/bernardx526/zkyd_mola_ws/build/core-ubsan -DCMAKE_BUILD_TYPE=Debug -DCMAKE_CXX_FLAGS="-fsanitize=undefined -fno-omit-frame-pointer" -DCMAKE_EXE_LINKER_FLAGS="-fsanitize=undefined"
cmake --build /home/bernardx526/zkyd_mola_ws/build/core-ubsan -j2
UBSAN_OPTIONS=halt_on_error=1:print_stacktrace=1 ctest --test-dir /home/bernardx526/zkyd_mola_ws/build/core-ubsan --output-on-failure
```

Expected: 全部通过，无 UBSan 报告。

- [ ] **Step 4: 写 Phase A 报告**

`phase-a-report.md` 必须列出九类缺陷、对应测试名、修复文件、Release/告警/UBSan 命令和实际结果；明确 ASan 是否执行及系统 GTSAM/Eigen allocator 限制，不把未完成的 ASan 声称为通过。

- [ ] **Step 5: 提交**

```bash
git add -A
git commit -m "refactor: complete phase a core correctness migration"
```

## Phase A 完成门槛

- 地图优化位姿、地图幂等、乱序相邻边、迟到丢弃、session 清理、坏配置、PRIOR key、矩阵校验、异常归属、队列和超时测试全部通过。
- 不存在 `double timestamp` 作为图身份或 map key。
- `slam_core_api` 和 `slam_engine` 能独立配置；core 不依赖 ROS、PCL、Open3D 或 pluginlib。
- Release、`-Werror`、UBSan 三套 fresh build 通过后才进入 Phase B。
