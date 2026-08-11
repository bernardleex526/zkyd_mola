# Phase B：动态插件实施计划

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task.

**Goal:** 把六类算法实现拆成独立共享库，通过 ROS 2 pluginlib 按 YAML 在重启时动态加载，并证明版本、类型、manifest、参数和重依赖隔离都能快速、可诊断地失败。

**Architecture:** 核心接口保持在 `slam_core_api`；`slam_ros_api` 只定义 ROS 侧 LMR source 契约；`slam_plugin_loader` 为每个接口持有独立的 `pluginlib::ClassLoader<Base>`，不使用通用基类向下转换。插件 class id、API 版本、能力和参数 schema 都安装到 ament index；Engine 只接收已经类型校验成功的 `PluginSet`。

**Tech Stack:** ROS 2 Humble、ament_cmake、pluginlib/class_loader、C++17、GTSAM、Open3D 0.14、GoogleTest、launch_testing。

**Depends on:** Phase A 完成且 fresh Release/UBSan 测试通过。

---

### Task 1：定义 ROS source 接口、manifest 元数据和 schema 解析器

**Files:**

- Create: `slam_ros/slam_ros_api/CMakeLists.txt`
- Create: `slam_ros/slam_ros_api/package.xml`
- Create: `slam_ros/slam_ros_api/include/zkyd_mola/ros/lmr_source_plugin.hpp`
- Create: `slam_ros/slam_plugin_loader/CMakeLists.txt`
- Create: `slam_ros/slam_plugin_loader/package.xml`
- Create: `slam_ros/slam_plugin_loader/include/zkyd_mola/plugin_loader/plugin_metadata.hpp`
- Create: `slam_ros/slam_plugin_loader/src/plugin_metadata.cpp`
- Create: `system_tests/plugin_loader/test_plugin_metadata.cpp`

- [ ] **Step 1: 写 metadata 失败测试**

测试缺 `class_id`、重复 class id、`api_version != 1`、base type 不匹配、缺 capability、schema 未声明参数和错误参数类型，均返回精确 `ErrorCode` 和 manifest 路径；有效 metadata 被解析成不可变值对象。

- [ ] **Step 2: 运行并确认失败**

```bash
source /opt/ros/humble/setup.bash
colcon build --base-paths /mnt/d/slam/zkyd_mola --build-base /home/bernardx526/zkyd_mola_ws/build/phase-b --install-base /home/bernardx526/zkyd_mola_ws/install/phase-b --log-base /home/bernardx526/zkyd_mola_ws/log/phase-b --packages-select slam_ros_api slam_plugin_loader
```

- [ ] **Step 3: 实现固定格式**

每个 `plugin_description.yaml` 必须有且仅有：`class_id`、`base_class`、`api_version`、`capabilities`、`parameters`。参数项包含 `type`、`required`、`default`、`minimum`、`maximum`；字符串枚举通过 `allowed` 表示。schema 解析器把 ROS 参数转换后的 `ParameterMap` 与 schema 比较，不接受未知字段。

`LmrSourcePlugin` 提供配置、session、start/stop、health 以及 `setFrameCallback(std::function<void(LocalMapFrame)>)`；它可以依赖 rclcpp node interfaces，但不得污染 core API。

- [ ] **Step 4: 测试并提交**

```bash
colcon test --base-paths /mnt/d/slam/zkyd_mola --build-base /home/bernardx526/zkyd_mola_ws/build/phase-b --install-base /home/bernardx526/zkyd_mola_ws/install/phase-b --log-base /home/bernardx526/zkyd_mola_ws/log/phase-b --packages-select slam_plugin_loader
colcon test-result --test-result-base /home/bernardx526/zkyd_mola_ws/build/phase-b --verbose
cd /mnt/d/slam/zkyd_mola
git add slam_ros/slam_ros_api slam_ros/slam_plugin_loader system_tests/plugin_loader
git commit -m "feat: define versioned plugin metadata"
```

---

### Task 2：实现六类类型化 Loader

**Files:**

- Create: `slam_ros/slam_plugin_loader/include/zkyd_mola/plugin_loader/typed_plugin_loader.hpp`
- Create: `slam_ros/slam_plugin_loader/include/zkyd_mola/plugin_loader/plugin_set_loader.hpp`
- Create: `slam_ros/slam_plugin_loader/src/plugin_set_loader.cpp`
- Create: `system_tests/test_plugins/CMakeLists.txt`
- Create: `system_tests/test_plugins/package.xml`
- Create: `system_tests/test_plugins/plugins.xml`
- Create: `system_tests/test_plugins/src/test_plugins.cpp`
- Create: `system_tests/plugin_loader/test_typed_loaders.cpp`

- [ ] **Step 1: 写 loader 契约测试**

为 `LmrSourcePlugin`、`LoopDetectorPlugin`、`RegistrationPlugin`、`BackendPlugin`、`GlobalMapPlugin`、`MapProjectionPlugin` 各导出一个有效 fake。逐类断言 discover、create、API 版本检查、configure、reset/start/stop 成功。再导出错误 API 版本和错误 base type 的 fake，断言装配失败且没有部分 `PluginSet` 泄漏。

- [ ] **Step 2: 运行测试确认失败**

```bash
colcon build --base-paths /mnt/d/slam/zkyd_mola --build-base /home/bernardx526/zkyd_mola_ws/build/phase-b --install-base /home/bernardx526/zkyd_mola_ws/install/phase-b --log-base /home/bernardx526/zkyd_mola_ws/log/phase-b --packages-up-to test_plugins
source /home/bernardx526/zkyd_mola_ws/install/phase-b/setup.bash
colcon test --base-paths /mnt/d/slam/zkyd_mola --build-base /home/bernardx526/zkyd_mola_ws/build/phase-b --install-base /home/bernardx526/zkyd_mola_ws/install/phase-b --log-base /home/bernardx526/zkyd_mola_ws/log/phase-b --packages-select slam_plugin_loader
```

- [ ] **Step 3: 实现 loader**

模板参数必须同时包含 Base 类型和 ROS package/base-class 字符串常量，禁止 `dynamic_cast`。`PluginSetLoader::load()` 先加载到局部 `LoadedPluginSet candidate`，六类全部成功后才返回；析构顺序为 Engine 停止、实例释放、ClassLoader 释放。

- [ ] **Step 4: 测试并提交**

```bash
colcon test --base-paths /mnt/d/slam/zkyd_mola --build-base /home/bernardx526/zkyd_mola_ws/build/phase-b --install-base /home/bernardx526/zkyd_mola_ws/install/phase-b --log-base /home/bernardx526/zkyd_mola_ws/log/phase-b --packages-select slam_plugin_loader test_plugins
colcon test-result --test-result-base /home/bernardx526/zkyd_mola_ws/build/phase-b --verbose
git add slam_ros/slam_plugin_loader system_tests/test_plugins system_tests/plugin_loader
git commit -m "feat: load slam plugins by typed interfaces"
```

---

### Task 3：把算法拆成独立共享插件

**Files:**

- Modify: `slam_plugins/backend_gtsam/CMakeLists.txt`
- Create: `slam_plugins/backend_gtsam/package.xml`
- Create: `slam_plugins/backend_gtsam/plugins.xml`
- Create: `slam_plugins/backend_gtsam/plugin_description.yaml`
- Modify: `slam_plugins/backend_gtsam/src/gtsam_backend.cpp`
- Modify: `slam_plugins/detector_scancontext/CMakeLists.txt`
- Create: `slam_plugins/detector_scancontext/package.xml`
- Create: `slam_plugins/detector_scancontext/plugins.xml`
- Create: `slam_plugins/detector_scancontext/plugin_description.yaml`
- Modify: `slam_plugins/detector_scancontext/src/scan_context_detector.cpp`
- Create: `slam_plugins/registration_open3d/CMakeLists.txt`
- Create: `slam_plugins/registration_open3d/package.xml`
- Create: `slam_plugins/registration_open3d/plugins.xml`
- Create: `slam_plugins/registration_open3d/plugin_description.yaml`
- Create: `slam_plugins/registration_open3d/include/zkyd_mola/registration_open3d/open3d_gicp_registration.hpp`
- Create: `slam_plugins/registration_open3d/src/open3d_gicp_registration.cpp`
- Modify: `slam_plugins/map_voxel/CMakeLists.txt`
- Create: `slam_plugins/map_voxel/package.xml`
- Create: `slam_plugins/map_voxel/plugins.xml`
- Create: `slam_plugins/map_voxel/plugin_description.yaml`
- Modify: `slam_plugins/map_voxel/src/voxel_global_map.cpp`
- Create: `slam_plugins/projection_occupancy/CMakeLists.txt`
- Create: `slam_plugins/projection_occupancy/package.xml`
- Create: `slam_plugins/projection_occupancy/plugins.xml`
- Create: `slam_plugins/projection_occupancy/plugin_description.yaml`
- Create: `slam_plugins/projection_occupancy/include/zkyd_mola/projection_occupancy/height_filtered_projection.hpp`
- Create: `slam_plugins/projection_occupancy/src/height_filtered_projection.cpp`
- Create: `system_tests/plugin_loader/test_real_plugins.cpp`

- [ ] **Step 1: 写真实插件加载和算法单测**

断言实际 class id：

```text
zkyd_mola/GtsamBackend
zkyd_mola/ScanContextDetector
zkyd_mola/Open3dGicpRegistration
zkyd_mola/VoxelGlobalMap
zkyd_mola/HeightFilteredProjection
```

Open3D 单测用固定随机种子生成非对称三维点集，施加已知 0.4m 平移和 0.12rad yaw，GICP 恢复误差小于 0.03m/0.02rad；低 overlap 数据返回 `converged=false`。Projection 单测验证高度窗、栅格值、原点和 revision 一致。

- [ ] **Step 2: 运行测试确认新插件缺失**

```bash
colcon build --base-paths /mnt/d/slam/zkyd_mola --build-base /home/bernardx526/zkyd_mola_ws/build/phase-b --install-base /home/bernardx526/zkyd_mola_ws/install/phase-b --log-base /home/bernardx526/zkyd_mola_ws/log/phase-b --packages-up-to slam_plugin_loader
```

- [ ] **Step 3: 实现并导出共享库**

每个包只链接自己的重依赖。`PLUGINLIB_EXPORT_CLASS` 放在各插件实现文件末尾。Open3D 转换函数只存在于 registration 包，GTSAM 转换函数只存在于 backend 包。每个包安装头、共享库、XML、YAML，并调用 `pluginlib_export_plugin_description_file`。

- [ ] **Step 4: 测试并提交**

```bash
colcon build --base-paths /mnt/d/slam/zkyd_mola --build-base /home/bernardx526/zkyd_mola_ws/build/phase-b --install-base /home/bernardx526/zkyd_mola_ws/install/phase-b --log-base /home/bernardx526/zkyd_mola_ws/log/phase-b --packages-up-to registration_open3d projection_occupancy
source /home/bernardx526/zkyd_mola_ws/install/phase-b/setup.bash
colcon test --base-paths /mnt/d/slam/zkyd_mola --build-base /home/bernardx526/zkyd_mola_ws/build/phase-b --install-base /home/bernardx526/zkyd_mola_ws/install/phase-b --log-base /home/bernardx526/zkyd_mola_ws/log/phase-b --packages-select backend_gtsam detector_scancontext registration_open3d map_voxel projection_occupancy slam_plugin_loader
colcon test-result --test-result-base /home/bernardx526/zkyd_mola_ws/build/phase-b --verbose
git add slam_plugins system_tests/plugin_loader
git commit -m "feat: export isolated slam algorithm plugins"
```

---

### Task 4：证明重依赖隔离

**Files:**

- Modify: `CMakeLists.txt`
- Modify: `slam_plugins/backend_gtsam/CMakeLists.txt`
- Modify: `slam_plugins/registration_open3d/CMakeLists.txt`
- Create: `scripts/ci/test_dependency_isolation.sh`
- Create: `docs/dependencies.md`

- [ ] **Step 1: 增加构建选项和失败前置测试**

根构建选项固定为 `ZKYD_ENABLE_GTSAM`、`ZKYD_ENABLE_OPEN3D`，默认 ON。关闭一个选项时只跳过对应插件，core、Engine、其余插件和相关测试必须保留。

- [ ] **Step 2: 实现隔离脚本**

脚本执行三组全新构建：全部启用、关闭 GTSAM、关闭 Open3D；每组检查 `compile_commands.json`，确认 core target 命令行不含 Open3D、GTSAM 或 ROS include 路径。

- [ ] **Step 3: 执行隔离验收**

```bash
bash /mnt/d/slam/zkyd_mola/scripts/ci/test_dependency_isolation.sh
```

Expected: 三组构建和适用测试通过；跳过原因写到 stdout，而不是伪装成插件已构建。

- [ ] **Step 4: 提交**

```bash
git add CMakeLists.txt slam_plugins scripts/ci/test_dependency_isolation.sh docs/dependencies.md
git commit -m "build: isolate optional slam dependencies"
```

---

### Task 5：实现“配置切换 + 重启加载”验收

**Files:**

- Create: `config/plugins/synthetic_stack_a.yaml`
- Create: `config/plugins/synthetic_stack_b.yaml`
- Create: `system_tests/plugin_loader/test_config_switch.cpp`
- Create: `system_tests/plugin_loader/test_bad_manifests.cpp`
- Create: `docs/plugin-authoring.md`

- [ ] **Step 1: 写配置切换测试**

Stack A 与 B 只改变同类插件的 `type` 和参数，不改 Engine 源码。每次创建全新 loader/Engine fixture，模拟进程重启，断言 diagnostics 记录实际 class id 和实例名，输出行为与 fake 的唯一标记一致。

- [ ] **Step 2: 写失败模式测试**

覆盖不存在 class id、错误 base、API 版本 2、缺 XML、重复 class id、未知参数、数组元素类型错误。所有失败都发生在 activate 前，已加载的其他实例被释放。

- [ ] **Step 3: 运行完整插件测试**

```bash
source /opt/ros/humble/setup.bash
source /home/bernardx526/zkyd_mola_ws/install/phase-b/setup.bash
colcon test --base-paths /mnt/d/slam/zkyd_mola --build-base /home/bernardx526/zkyd_mola_ws/build/phase-b --install-base /home/bernardx526/zkyd_mola_ws/install/phase-b --log-base /home/bernardx526/zkyd_mola_ws/log/phase-b --packages-select slam_plugin_loader test_plugins
colcon test-result --test-result-base /home/bernardx526/zkyd_mola_ws/build/phase-b --verbose
```

- [ ] **Step 4: 提交**

```bash
git add config/plugins system_tests/plugin_loader docs/plugin-authoring.md
git commit -m "test: verify restart based plugin switching"
```

## Phase B 完成门槛

- 六类 Loader 均通过发现、创建、版本、配置、生命周期和释放测试。
- 五个生产算法插件均为独立共享库，ROS source 插件接口已就绪。
- YAML 切换不需要修改 Engine 或重新链接主程序，但必须重启加载；不实现热切换。
- 缺 Open3D/GTSAM 时无关组件仍可构建和测试。
- pluginlib、ROS、Open3D、GTSAM 头文件没有进入 `slam_core_api` 或 `slam_engine`。
