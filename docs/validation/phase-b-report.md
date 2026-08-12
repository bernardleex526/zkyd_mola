# Phase B 动态插件验收报告

- 验收日期：2026-08-12
- 源码目录：`D:\slam\zkyd_mola`（WSL：`/mnt/d/slam/zkyd_mola`）
- 分支：`feature/phase-a-core-correctness`
- 被验收代码提交：`8816bd65b71c0c0be3eee659a895932e29ad3c5b`
- 环境：WSL2 Ubuntu 22.04、ROS 2 Humble、GNU C++ 11.4.0、CMake 3.22.1、Open3D 0.14.1、GTSAM 4.2.0

## 1. 结论

Phase B 的“配置切换 + 进程重启加载”动态插件目标已经达到，可以进入下一阶段集成。六类插件均具有类型化 loader；五个生产算法实现已拆成独立共享库；metadata、参数 schema、能力、API 版本和 pluginlib 类型在激活前完成校验；任一插件失败不会泄漏部分 `PluginSet`；Open3D 与 GTSAM 可独立关闭，且未污染 core。

本结论仅覆盖 Phase B。FAST-LIO2/ROS source 实现、`slam_node`、TF/地图发布、导航/Nav2 和 rosbag/实机验收属于后续阶段，本报告不将它们标记为完成。

## 2. 已实现的插件边界

| 角色 | C++ 接口 | Loader | 当前生产实现 |
| --- | --- | --- | --- |
| source | `zkyd::LmrSourcePlugin` | `SourcePluginLoader` | 接口已就绪，具体 ROS source 待后续阶段 |
| detector | `zkyd::LoopDetectorPlugin` | `LoopDetectorPluginLoader` | `zkyd_mola/ScanContextDetector` |
| registration | `zkyd::RegistrationPlugin` | `RegistrationPluginLoader` | `zkyd_mola/Open3dGicpRegistration` |
| backend | `zkyd::BackendPlugin` | `BackendPluginLoader` | `zkyd_mola/GtsamBackend` |
| global_map | `zkyd::GlobalMapPlugin` | `GlobalMapPluginLoader` | `zkyd_mola/VoxelGlobalMap` |
| projection | `zkyd::MapProjectionPlugin` | `MapProjectionPluginLoader` | `zkyd_mola/HeightFilteredProjection` |

六个 loader 直接以各自基类实例化 `pluginlib::ClassLoader<Base>`，代码扫描确认 loader 中不存在 `dynamic_cast`。算法接口仍位于 `slam_core_api`，ROS source 契约单独位于 `slam_ros_api`，pluginlib catalog 统一在 ROS 边界注册。

## 3. 配置、metadata 与生命周期

每个 metadata 顶层固定为 `class_id`、`base_class`、`api_version`、`capabilities` 和 `parameters`。当前只接受 API 版本 1；参数 schema 支持标量/同类型数组、必填项、默认值、数值边界和字符串枚举，不接受未知字段或未知参数。

装配配置完整声明 source、detector、registration、backend、global_map、projection 六个角色。每项固定包含实例 `name`、pluginlib `type`、`manifest`、`required_capabilities` 和 `params`；相对 manifest 路径以配置文件目录为基准解析。

`PluginSetLoader::load()` 使用局部候选集完成 metadata、能力、参数、class ID、对象 API 版本及 configure 校验，六个实例全部成功后才返回 `LoadedPluginSet`。每个返回的插件 `shared_ptr` 都共同持有 LoaderBundle；即使 Engine 复制了实例且 `LoadedPluginSet` 已销毁，ClassLoader 仍会存活到最后一个插件实例释放。共同所有者的析构顺序固定为插件实例先、ClassLoader 后。

配置切换测试分别加载 Stack A 与 Stack B，并在两次运行之间完全销毁 Engine、插件实例和 loader。测试确认 detector 从 `zkyd_mola_test/TestDetector`/`detector_a`/marker 11 切换为 `zkyd_mola_test/TestDetectorAlternate`/`detector_b`/marker 22，Engine 源码不变，且两次销毁后存活插件计数均为 0。这证明的是重启加载，不是热切换。

## 4. TDD 与提交记录

Phase B 按任务先建立失败测试，再补最小实现和回归测试。Task 5 的红灯基线为配置切换和坏 manifest 测试因缺少 `plugin_config.hpp` 无法编译；实现配置解析、diagnostics 与测试可观测性后转绿。

- `cdde0be` `build: export core packages for colcon`
- `5b5840e` `feat: define versioned plugin metadata`
- `8d65b90` `feat: load slam plugins by typed interfaces`
- `e41138e` `feat: export isolated slam algorithm plugins`
- `4107240` `build: isolate optional slam dependencies`
- `d41407a` `test: verify restart based plugin switching`
- `8816bd6` `fix: retain class loaders for escaped plugins`

## 5. Fresh Release/Werror 验收

使用全新的 build/install/log 目录构建 10 个 ament 包：

```bash
colcon build \
  --build-base /home/bernardx526/zkyd_mola_ws/build/phase-b-task5-strict \
  --install-base /home/bernardx526/zkyd_mola_ws/install/phase-b-task5-strict \
  --packages-up-to slam_plugin_loader \
  --cmake-args -DCMAKE_BUILD_TYPE=Release \
    '-DCMAKE_CXX_FLAGS=-Wall -Wextra -Wpedantic -Werror'
```

结果：10/10 包构建成功，无警告升级错误。`slam_plugin_loader` 的 5 个测试可执行文件全部通过，包含 20 个 GoogleTest case；`colcon test-result` 汇总为 `25 tests, 0 errors, 0 failures, 0 skipped`。

覆盖内容：

- 6 项 metadata/schema 测试；
- 5 项六类 loader、生命周期、事务装配和逃逸实例 loader 保活测试；
- 4 项真实插件测试，包括 Open3D GICP 已知变换、低重叠失败和高度过滤投影；
- 1 项配置 A/B 重启切换测试；
- 4 项坏 manifest/配置测试。

失败矩阵明确覆盖不存在的 class ID、错误 base、对象 API 不匹配、metadata API 2、缺少 XML 注册、重复 class ID、未知参数和混合类型数组。所有失败均发生在 Engine activate 前，且存活插件计数回到 0。

## 6. Fresh UBSan 验收

另用全新的 `phase-b-ubsan` build/install 目录，以 Debug、`-fsanitize=undefined -fno-omit-frame-pointer` 构建同一组 10 个包，并设置：

```bash
UBSAN_OPTIONS=halt_on_error=1:print_stacktrace=1
```

结果：10/10 包构建成功；插件测试汇总仍为 `25 tests, 0 errors, 0 failures, 0 skipped`；无 UBSan 报告。

本次未执行 ASan，因此不声明 ASan 通过。系统 Open3D/GTSAM 不是随项目以同一 sanitizer 选项构建，若后续把 ASan 设为门禁，应提供统一受控的依赖构建环境。

## 7. 重依赖隔离矩阵

执行 `scripts/ci/test_dependency_isolation.sh`，每个变体使用独立的 `/tmp` fresh 构建目录：

| 变体 | 期望 | 实际测试 | 结果 |
| --- | --- | --- | --- |
| `ZKYD_ENABLE_GTSAM=OFF` | 不生成 backend_gtsam，共余模块保留 | 50/50 | 通过 |
| `ZKYD_ENABLE_OPEN3D=OFF` | 不生成 registration_open3d，共余模块保留 | 58/58 | 通过 |
| 两项均为 `ON` | 五个生产插件全部生成 | 58/58 | 通过 |

三个变体的 `compile_commands.json` 均完成扫描；`slam_core_api` 的编译命令没有 Open3D、GTSAM、pluginlib、ROS 或 PCL 路径。额外源代码扫描也确认 `slam_core_api` 和 `slam_engine` 不包含上述依赖头文件。

## 8. 已知边界与下一阶段入口

- 当前 synthetic Stack A/B 用于证明装配机制，不是 X30 + MID360/M20 的生产配置。
- source 只有 `LmrSourcePlugin` 接口，尚未接入 FAST-LIO2、Livox 消息、时间同步或真实 LMR 数据流。
- 尚无 `slam_node` 进程级生命周期编排、TF 树、PointCloud2/OccupancyGrid/轨迹发布和地图持久化。
- 尚未接入 Nav2、腿轮底盘控制/里程计桥接，也未完成 rosbag 回放、launch_testing、实机故障注入或性能门禁。
- 配置中的相对 manifest 路径适合源码树验收；安装部署阶段需要由 launch/包共享目录提供稳定路径。
- 按已确认需求不实现热切换；生产切换流程必须停止数据源和 Engine、销毁整个插件栈、替换配置并重启进程。

Phase C 应从真实 ROS source 与 `slam_node` 进程装配开始，在不修改 Engine 算法契约的前提下完成 FAST-LIO2/Open3D 输入、TF/地图发布和 rosbag 端到端验收，再进入导航与机器人桥接。
