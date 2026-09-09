# SLAM 插件开发与接入约定

本项目通过 ROS 2 `pluginlib` 在进程启动时装配算法栈。配置改变后必须完整停止当前 Engine、销毁插件实例并重启进程加载；当前设计不支持也不承诺运行期热切换。

## 1. 六类插件接口

| 配置角色 | C++ 基类 | 所属接口包 |
| --- | --- | --- |
| `source` | `zkyd::LmrSourcePlugin` | `slam_ros_api` |
| `detector` | `zkyd::LoopDetectorPlugin` | `slam_core_api` |
| `registration` | `zkyd::RegistrationPlugin` | `slam_core_api` |
| `backend` | `zkyd::BackendPlugin` | `slam_core_api` |
| `global_map` | `zkyd::GlobalMapPlugin` | `slam_core_api` |
| `projection` | `zkyd::MapProjectionPlugin` | `slam_core_api` |

所有类都必须实现 `PluginBase` 的 API 版本、配置、session、启停和健康状态接口。算法接口不得依赖 ROS、pluginlib、Open3D、GTSAM 或 PCL；ROS 输入适配只能放在 `slam_ros_api` 及其实现包中。

`class_id` 是 pluginlib 注册的稳定类型标识，例如 `zkyd_mola/Open3dGicpRegistration`；`name` 是一次运行中的实例名，例如 `front_lidar_registration`。二者不可混用，错误报告使用实例名定位运行对象，diagnostics 同时记录实例名和实际类 ID。

## 2. 插件包结构

每个生产插件是独立 ament 包和独立共享库，至少包含：

```text
my_plugin/
├── CMakeLists.txt
├── package.xml
├── plugins.xml
├── plugin_description.yaml
├── include/...
└── src/...
```

实现文件末尾导出准确的基类：

```cpp
#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(my_namespace::MyBackend, zkyd::BackendPlugin)
```

`plugins.xml` 中的 `name` 必须与 metadata 的 `class_id` 完全一致，`type` 是完整 C++ 类型，`base_class_type` 必须是上表中的准确基类。CMake 使用 ROS 边界的统一 catalog 类别：

```cmake
add_library(my_backend SHARED src/my_backend.cpp)
ament_target_dependencies(my_backend pluginlib)
pluginlib_export_plugin_description_file(slam_ros_api plugins.xml)
install(FILES plugin_description.yaml DESTINATION share/${PROJECT_NAME})
```

共享库、公开头文件、`plugins.xml` 和 `plugin_description.yaml` 都必须安装。重依赖只链接到实际使用它的插件包；不得向 core 或其他算法插件传递 include path 或链接依赖。

## 3. Metadata 契约

`plugin_description.yaml` 顶层必须且只能包含以下五个字段：

```yaml
class_id: zkyd_mola/MyBackend
base_class: zkyd::BackendPlugin
api_version: 2
capabilities: [pose_graph]
parameters:
  max_iterations:
    type: int64
    required: false
    default: 64
    minimum: 1
```

- 当前唯一支持的 `api_version` 是 `1`。
- `capabilities` 必须列出插件实际提供、可供装配配置检查的能力。
- 参数类型只允许 `bool`、`int64`、`double`、`string`、`int64_array`、`double_array`、`string_array`。
- 每个参数 schema 使用 `type`、`required`，并可按类型使用 `default`、`minimum`、`maximum` 或字符串枚举 `allowed`。
- 未声明参数、错误类型、混合类型数组、越界数值、缺少必填参数和不在 `allowed` 内的字符串都会在实例激活前失败。
- 同一 catalog 中不得出现重复 `class_id`。

## 4. 运行配置

装配配置必须且只能有 `plugins` 顶层项，并完整声明六个角色。每个角色必须且只能提供 `name`、`type`、`manifest`、`required_capabilities` 和 `params`：

```yaml
plugins:
  backend:
    name: mapping_backend
    type: zkyd_mola/GtsamBackend
    manifest: ../../slam_plugins/backend_gtsam/plugin_description.yaml
    required_capabilities: [pose_graph]
    params: {}
  # source、detector、registration、global_map、projection 同样必须声明
```

相对 `manifest` 路径以装配配置文件所在目录为基准解析。加载器依次校验 YAML 结构、metadata、基类、API 版本、class ID、能力和参数，再创建及配置六个实例；任意一步失败都不会返回部分 `PluginSet`，已经创建的临时实例会立即释放。

## 5. 生命周期和重启切换

正确的拥有关系是：

```text
PluginSetLoader / ClassLoader
└── LoadedPluginSet
    ├── source 实例
    └── Engine 使用的五类算法实例
```

每个动态加载的插件 `shared_ptr` 都会共同持有 LoaderBundle，因此 Engine 复制插件实例后，即使 `LoadedPluginSet` 先销毁也不会提前释放 ClassLoader；最后一个插件引用释放时仍按插件实例先、ClassLoader 后的顺序析构。调用方依然应先停止并销毁 Engine，且不得保存超过所属 session 生命周期的裸指针。

切换配置时执行以下流程：停止输入源和 Engine，销毁 Engine，销毁完整的 `LoadedPluginSet` 与 loader，替换 YAML，然后启动新进程并重新加载。不要在同一 Engine 实例内替换单个插件。

## 6. 接入检查清单

- 共享库仅链接该算法实际需要的依赖。
- `PLUGINLIB_EXPORT_CLASS`、XML、metadata 三处 class/base 完全一致。
- `apiVersion()` 返回 `zkyd::kPluginApiVersion`。
- metadata 只有规定字段，参数具有明确类型、默认值和边界。
- 有成功加载、configure、session、start/stop、health 和销毁测试。
- 有错误 base、错误 API、缺少 XML、无效参数等失败测试，且失败发生在 activate 之前。
- 两套配置通过“销毁后重建”证明 class ID、实例名和参数行为确实切换。
- 在缺少该插件重依赖时，core、Engine 和其他插件仍可构建及测试。


## Core API 2: scan observations

Core API 2 changes the C++ layout of `LocalMapFrame` and `MapRevision`.
Rebuild every core consumer and plugin; API 1 manifests/objects must be rejected.
The frozen ROS ProviderFrameV1 wire layout is unchanged.

`LocalMapFrame.observation_origin`, when present, declares that `local_cloud`
contains returns from a single scan, with a common origin in `cloud_frame`.
Leave it absent for aggregated local maps, unknown calibration, or sources that
cannot make this guarantee. It is a per-scan approximation for deskewed scans,
not a replacement for per-point motion compensation or multiple sensor origins.
The source parameter `observation_origin_in_cloud` is empty by default; three
finite coordinates opt in. FAST-LIO launch configurations bind IMU←lidar
translation because its published body cloud is expressed in the IMU frame.

The host transforms the origin alongside the cloud into base. VoxelGlobalMap
transforms both using the optimized keyframe pose and attaches immutable
`ScanObservation` batches to that same map revision. Copies of a revision share
these observation batches. A custom global-map plugin may omit observations;
projection then produces occupied/unknown cells without inferring free space.
Observation geometry is runtime data; the existing archive persists the derived
occupancy grid. Loading a point-only archive cannot recover scan origins.

HeightFilteredProjection initializes unknown cells, inserts occupied returns,
then traverses continuous rays through grid boundaries. Occupied cells stop rays
and cannot be cleared by another return. Only origins and returns within the
configured map-frame height band clear cells; this is a flat-world 2D slice,
not a full 3D traversability guarantee. Ground/obstacle band selection must match
the robot/map reference. The default grid allocation limit is 16 million cells
(`max_grid_cells`, at most 100 million). Invalid transformed geometry is rejected
before replacing the previous valid map snapshot.
