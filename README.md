# zkyd_mola

面向多机器人、多传感器和多运行场景的模块化 SLAM、定位与导航系统。系统借鉴 MOLA 的模块解耦思想，但核心数据契约、调度器、ROS 2 接口、Provider 接入协议、安全监督和启动编排均由本仓库独立实现。

> **状态日期：2026-09-09：核心修复与集成验证已完成一轮，完整产品验收仍在进行**
>
> 四层架构、Provider 与算法插件已具备基础实现。协方差、非零外参、回环鲁棒性、地图/TF 门控、点云时间适配和静止 AMCL 更新已完成验证。核心测试 85/85 通过，ROS 回归 288 项通过；公开 Avia 回放和归档定位 authority 验证通过。核心构建或单个检查器通过不代表完整建图精度、真值误差或全部导航场景已经验收。
>
> 算法采用“配置切换 + 重启加载”，不支持运行中无缝热切换。最新实测范围、失败结果及剩余工作见 [修复与验收状态](docs/validation/status.md)。

---

## 1. 项目目标

`zkyd_mola` 的目标不是把某一个 SLAM 算法直接写死在机器人程序中，而是建立一套稳定的系统边界，使下列内容可以独立替换：

- 机器人型号、运动学、传感器组合和外参；
- 建图算法，例如 FAST-LIO2、LIO-SAM、Cartographer 或其他自研算法；
- 定位算法，例如 AMCL、NDT、ICP、激光重定位或视觉定位；
- 导航规划器和控制器，例如 NavFn、Smac、DWB、Regulated Pure Pursuit；
- 算法进程的实现语言和内部架构；
- 测试数据源，例如真机传感器、ROS 2 bag 或仿真。

系统必须长期保持以下安全和一致性约束：

1. `slam_node` 是 canonical `map -> odom` 的唯一发布者；
2. Provider 只提交位姿、里程计、局部地图和状态，不直接发布 canonical 全局 TF；
3. Nav2 不允许直接向底盘 `/cmd_vel` 发布速度；
4. `system_supervisor` 是 `/cmd_vel` 的唯一安全出口；
5. 定位地图、初始位姿或定位健康状态异常时必须 fail-closed；
6. map_server 使用的 `map.yaml` 与 `slam_node` 使用的 MOLA archive 必须来自同一次保存；
7. 算法切换不得要求修改 `slam_node`、Supervisor 或其他算法内部代码。

---

## 2. 当前系统结论

### 2.1 已经具备的切换能力

| 维度 | 当前实现 | 切换方式 | 当前限制 |
| --- | --- | --- | --- |
| 机器人 | differential、ackermann、omnidirectional Profile | 替换 `robot_profile` YAML | 新机器人必须填写真实外参和限制 |
| 建图算法 | FAST-LIO2 Provider；支持 adapter 和原生 Provider 两种模式 | 替换 mapping Provider manifest | 新算法需满足 Provider 契约 |
| 定位算法 | AMCL Provider；接口允许接入其他定位器 | 替换 localization Provider manifest | 当前只有 AMCL 参考实现 |
| 导航规划器 | NavFn、Smac Hybrid 等 | 替换 Nav2 YAML | 需要针对场景调参和验证 |
| 导航控制器 | DWB、Regulated Pure Pursuit 等 | 替换 Nav2 YAML | 需要匹配底盘运动学 |
| 兼容接口 | Provider V1、V2、V2 → V1 bridge | 配置 bridge | V1 形状冻结，不再扩展 |
| 算法运行时切换 | 配置重启 | 修改配置后重启相关 launch | 暂不支持无缝热切换 |

### 2.2 已验证结果（2026-09-09）

- 核心 CTest：85/85 通过；ROS 回归：288 tests、0 errors、0 failures、1 skipped。
- 公开 FAST-LIO Avia quick-shack bag：491 个激光帧、9953 个 IMU，固定 Avia 外参回放；最终 reviewed-v1 的原始/优化轨迹长度约为 6.826/6.808 m。该数据没有真值，不能据此声称 ATE/RPE 或绝对建图精度。
- 已验证协方差轴转换、右切空间信息矩阵、非零平移信息矩阵边界、异常回环鲁棒损失、倾斜姿态初值和 FAST-LIO 上游补丁。
- 已验证归档地图加载、定位节点 Active 状态以及 `/map` 单一发布者；Gazebo TurtleBot3 闭环已启动并验证 `/cmd_vel` 由 Supervisor 独占。
- 验证记录见 [Avia reviewed checkpoint](docs/validation/avia-reviewed-20260909/README.md)。

### 2.2 当前默认组合

- Robot Profile：`system_bringup/config/robots/differential.yaml`
- Mapping Provider：`system_bringup/config/providers/fastlio2.yaml`
- Localization Provider：`system_bringup/config/providers/amcl.yaml`
- Navigation：`system_bringup/config/nav2_navfn_dwb.yaml`
- 可选 Navigation：`system_bringup/config/nav2_smac_rpp.yaml`

---

## 3. 四层架构

```text
┌─────────────────────────────────────────────────────────────┐
│ Layer 4: Navigation Provider / Nav2                         │
│ planner + controller + behavior tree                       │
│                         │ /cmd_vel_nav                      │
└─────────────────────────┼───────────────────────────────────┘
                          ▼
┌─────────────────────────────────────────────────────────────┐
│ Layer 3: SLAM/System Supervisor                            │
│ slam_node: map/pose/TF authority                           │
│ system_supervisor: health gates + /cmd_vel safety output   │
└─────────────────────────▲───────────────────────────────────┘
                          │ Provider V1/V2 contract
┌─────────────────────────┴───────────────────────────────────┐
│ Layer 2: SLAM / Localization Provider                      │
│ algorithm + adapter, or native Provider                    │
│ FAST-LIO2 / AMCL / future third-party algorithms           │
└─────────────────────────▲───────────────────────────────────┘
                          │ capabilities + frame bindings
┌─────────────────────────┴───────────────────────────────────┐
│ Layer 1: Robot Profile                                     │
│ frames + sensors + extrinsics + kinematics + limits        │
└─────────────────────────────────────────────────────────────┘
```

详细设计见 `docs/architecture/four-layer.md`。

### 3.1 Layer 1：Robot Profile

Robot Profile 描述机器人本体，而不是某个算法的参数。配置内容包括：

- robot ID 和 ROS namespace；
- canonical `map`、`odom`、`base`、`lidar`、`imu` frame；
- 差速、阿克曼或全向运动学；
- footprint；
- 最大速度和加速度；
- 传感器类型、topic、frame、parent frame；
- 传感器六自由度外参；
- CPU、内存和 GPU 能力；
- Provider 所需能力的兼容性校验。

当前示例：

- `system_bringup/config/robots/differential.yaml`
- `system_bringup/config/robots/ackermann.yaml`
- `system_bringup/config/robots/omnidirectional.yaml`

Profile 加载后会在 `/robot/profile` 发布标准化信息，并可根据 profile 发布传感器静态 TF。

### 3.2 Layer 2：SLAM / Localization Provider

Provider manifest 决定：

- Provider ID、模式和 namespace；
- 算法 package、executable 和 lifecycle 属性；
- 参数文件和参数绑定；
- topic remapping；
- frame bindings；
- auxiliary nodes；
- adapter 是否启用；
- Provider capabilities；
- 对 Robot Profile 的传感器和算力要求。

支持两种接入模式：

#### A. 算法 + Adapter

适合 FAST-LIO2、AMCL 等既有算法。算法继续使用自身 ROS 接口，仓库内 adapter 将其输出转换成 Provider 公共契约。

```yaml
adapter:
  enabled: true
  package: fastlio2_adapter
  executable: fastlio2_provider
```

#### B. 原生 Provider

新算法可以直接实现 Provider endpoints，不再启动额外 adapter。

```yaml
adapter:
  enabled: false
```

Provider 接口有 V1 和 V2 两代：

- V1 保持冻结，保障已有接入方；
- V2 增加 robot namespace、sensor identity/type、calibration revision、clock health 和 clock offset；
- `provider_compat` 提供 V2 → V1 bridge；
- clock health 异常时，bridge 会降低 V1 健康状态，而不是静默丢失风险信息。

### 3.3 Layer 3：SLAM/System Supervisor

`slam_node` 负责：

- mapping/localization Provider 会话接入；
- 位姿、时间戳、frame 和 covariance 门禁；
- 生命周期和事务状态；
- canonical `map -> odom`；
- 路径、点云地图和 occupancy map 发布；
- 地图 archive 保存、校验和加载；
- 初始位姿服务；
- Provider session 和运行状态隔离。

`system_supervisor` 负责：

- 监听 `/slam/status`；
- 检查 SLAM 生命周期、运行模式和健康状态；
- 检查 `/slam/pose` 新鲜度；
- 检查 `map -> base_link` TF 可用性和新鲜度；
- 检查 `/map` 有效性和新鲜度；
- 仅在所有条件满足时把 `/cmd_vel_nav` 转发到 `/cmd_vel`；
- 任一条件失败时周期发布零速度；
- 恢复后不重放失效的旧速度命令；
- 在 `/system/safety_state` 发布安全状态。

### 3.4 Layer 4：Navigation Provider / Nav2

Nav2 保持其原生 planner/controller 插件体系，但启动层强制速度隔离：

```text
Nav2 controller/behavior/velocity_smoother
                  │
                  ▼
           /cmd_vel_nav
                  │
                  ▼
        system_supervisor
                  │
                  ▼
             /cmd_vel
```

已经提供：

- `nav2_navfn_dwb.yaml`：NavFn + DWB；
- `nav2_smac_rpp.yaml`：Smac Hybrid + Regulated Pure Pursuit；
- `nav2_differential.yaml`：差速机器人参数基线；
- `nav2_ackermann.yaml`：阿克曼机器人参数基线；
- `nav2_omnidirectional.yaml`：全向机器人参数基线。

---

## 4. TF、地图和速度权威

### 4.1 TF authority

| TF | 唯一责任方 |
| --- | --- |
| `map -> odom` | `slam_node` |
| `odom -> base_link` | 里程计 Provider/adapter |
| `base_link -> lidar_link` | Robot Profile/static TF |
| `base_link -> imu_link` | Robot Profile/static TF |

定位 Provider 应提交原子配对的：

- `T_map_base`
- `T_odom_base`

`slam_node` 计算：

```text
T_map_odom = T_map_base × inverse(T_odom_base)
```

AMCL 配置中必须保持：

```yaml
tf_broadcast: false
```

### 4.2 地图 authority

一次地图保存会产生：

```text
<archive>/
├── map.pcd
├── map.pgm
├── map.yaml
├── trajectory.csv
└── session.json
```

其中：

- `map.pcd`：3D 地图；
- `map.pgm` + `map.yaml`：Nav2/map_server 使用的 2D occupancy map；
- `trajectory.csv`：优化后的关键帧轨迹；
- `session.json`：frame、revision、插件、参数摘要、计数和文件 SHA-256。

定位启动时必须让：

- `map_yaml` 指向 archive 中的 `map.yaml`；
- `map_archive` 指向同一 archive 目录。

不得混用不同建图会话产生的 2D 地图和 archive。

### 4.3 速度 authority

Nav2 进程不得成为 `/cmd_vel` publisher。当前 ROS graph probe 已验证：

```text
/cmd_vel      -> 无 Nav2 publisher
/cmd_vel_nav  -> controller_server / behavior_server / velocity_smoother
```

最终底盘驱动只能订阅 Supervisor 输出的 `/cmd_vel`。

---

## 5. 仓库结构

```text
zkyd_mola/
├── slam_core_api/                 # 纯 C++17 数据类型、状态和算法接口
├── slam_engine/                   # 生命周期、队列、图优化和地图编排
├── slam_plugins/
│   ├── backend_gtsam/             # GTSAM pose graph backend
│   ├── detector_scancontext/      # ScanContext 回环候选检测
│   ├── registration_open3d/       # Open3D GICP 几何验证
│   ├── map_voxel/                 # 优化轨迹驱动的体素地图
│   └── projection_occupancy/      # 3D 到 2D occupancy 投影
├── slam_ros/
│   ├── slam_interfaces/           # Provider、SLAM message/service 定义
│   ├── slam_ros_api/              # ROS 插件/来源 API
│   ├── slam_plugin_loader/        # pluginlib 动态加载
│   ├── slam_node/                 # SLAM 生命周期和全局 authority
│   ├── provider_source/           # Provider 数据源插件
│   ├── fastlio2_adapter/          # FAST-LIO2 adapter 和乱序处理
│   ├── localization_provider/     # AMCL Provider 和定位 bootstrap
│   ├── robot_profile/             # Robot Profile 解析、校验和发布
│   ├── system_supervisor/         # 导航安全监督和速度门禁
│   └── provider_compat/           # Provider V2 → V1 bridge
├── system_bringup/
│   ├── config/providers/          # mapping/localization manifests
│   ├── config/robots/             # Robot Profiles
│   ├── config/nav2_*.yaml         # Nav2 planner/controller 配置
│   └── launch/                    # mapping/localization/navigation/autonomy
├── system_tests/
│   ├── bag_validation/            # MID-360 bag 验收工具
│   ├── gates/                     # performance/recovery gate tests
│   └── ros/                       # TF、接口和 authority tests
├── third_party/                   # 固定依赖版本、patch 和接入契约
├── scripts/                       # workspace、contract、bag、性能和恢复脚本
├── docs/                          # 架构、API、地图格式和验收记录
├── Dockerfile
├── .devcontainer/
└── .github/workflows/ci.yml
```

---

## 6. 环境要求

推荐环境：

- Windows 10/11 + WSL2；
- Ubuntu 22.04；
- ROS 2 Humble；
- Python 3.10；
- CMake 3.16+；
- C++17；
- colcon、rosdep、vcstool；
- Eigen3、yaml-cpp、GTSAM、Open3D；
- Nav2；
- FAST-LIO2、Livox-SDK2、livox_ros_driver2。

当前工作区约定：

```text
Windows source: D:\slam\zkyd_mola
WSL source:     /mnt/d/slam/zkyd_mola
WSL workspace:  /home/bernardx526/zkyd_mola_ws
```

仓库根目录包含 `COLCON_IGNORE`，因为根目录同时是 standalone CMake superbuild。ROS 2 构建必须使用 `scripts/setup_wsl_workspace.sh` 创建的 package mirror，或者给 `colcon --base-paths` 显式传入 package 目录。

不要把大型 build/install/log 输出放在 NTFS 源码目录中，推荐放在 WSL ext4 工作区。

---

## 7. 首次准备 WSL 工作区

从一个干净的 ROS 2 Humble shell 开始，避免叠加 X30/M20 的旧 overlay：

```bash
source /opt/ros/humble/setup.bash
sudo apt update
sudo apt install -y \
  python3-colcon-common-extensions \
  python3-rosdep \
  python3-vcstool \
  python3-pip \
  python3-pytest \
  python3-yaml

bash /mnt/d/slam/zkyd_mola/scripts/setup_wsl_workspace.sh
source /home/bernardx526/zkyd_mola_ws/vendor_setup.bash
```

该脚本会：

1. 检查源码是否位于 `/mnt/d/slam/zkyd_mola`；
2. 拒绝混入 X30/M20 旧 overlay；
3. 创建 package mirror；
4. 使用 `.repos` 文件获取固定版本的第三方依赖；
5. 校验第三方仓库 SHA；
6. 应用仓库维护的 FAST-LIO2 兼容 patch；
7. 构建 workspace-local Livox-SDK2；
8. 生成 `vendor_setup.bash`。

可以使用环境变量改变 WSL workspace：

```bash
export ZKYD_MOLA_WS=/home/$USER/zkyd_mola_ws
bash /mnt/d/slam/zkyd_mola/scripts/setup_wsl_workspace.sh
```

当前 setup 脚本仍要求源码位于固定的 `/mnt/d/slam/zkyd_mola`；源码路径参数化列在后续待完成事项中。

---

## 8. 构建

### 8.1 构建纯 C++ 核心

纯核心不依赖 ROS，可用于快速验证算法契约：

```bash
cmake -S /mnt/d/slam/zkyd_mola \
  -B /home/bernardx526/zkyd_mola_ws/build/core-release \
  -DCMAKE_BUILD_TYPE=Release

cmake --build \
  /home/bernardx526/zkyd_mola_ws/build/core-release \
  --parallel 2

ctest --test-dir \
  /home/bernardx526/zkyd_mola_ws/build/core-release \
  --output-on-failure
```

可选依赖开关：

```bash
-DZKYD_ENABLE_GTSAM=ON|OFF
-DZKYD_ENABLE_OPEN3D=ON|OFF
```

### 8.2 构建 Livox driver

```bash
source /opt/ros/humble/setup.bash
source /home/bernardx526/zkyd_mola_ws/vendor_setup.bash
cd /home/bernardx526/zkyd_mola_ws

rosdep install --from-paths src --ignore-src -r -y --rosdistro humble

colcon build \
  --base-paths src \
  --build-base build/vendor \
  --install-base install/vendor \
  --log-base log/vendor \
  --packages-select livox_ros_driver2 \
  --cmake-args \
    -DCMAKE_BUILD_TYPE=Release \
    -DROS_EDITION=ROS2 \
    -DHUMBLE_ROS=humble
```

### 8.3 构建完整 ROS 软件栈

```bash
source /opt/ros/humble/setup.bash
source /home/bernardx526/zkyd_mola_ws/vendor_setup.bash
source /home/bernardx526/zkyd_mola_ws/install/vendor/setup.bash
cd /home/bernardx526/zkyd_mola_ws

colcon build \
  --base-paths src/zkyd_mola_packages src/vendor \
  --build-base build/release \
  --install-base install/release \
  --log-base log/release \
  --packages-up-to system_bringup \
  --cmake-args \
    -DCMAKE_BUILD_TYPE=Release \
    -DAMENT_CMAKE_SYMLINK_INSTALL=OFF

source /home/bernardx526/zkyd_mola_ws/install/release/setup.bash
```

不要在同一个 build 目录中反复切换 symlink install 和 copied install。

### 8.4 当前已验证的软件构建

本次四层架构验证使用了以下 9 个关键包：

- `slam_interfaces`
- `provider_source`
- `slam_node`
- `fastlio2_adapter`
- `robot_profile`
- `localization_provider`
- `system_supervisor`
- `provider_compat`
- `system_bringup`

验证结果：

```text
Summary: 9 packages finished [1min 36s]
```

这不是“仓库所有可选 package 和所有第三方组合均已构建”的声明。

---

## 9. 启动建图

### 9.1 Provider 化建图

```bash
source /opt/ros/humble/setup.bash
source /home/bernardx526/zkyd_mola_ws/vendor_setup.bash
source /home/bernardx526/zkyd_mola_ws/install/release/setup.bash

ros2 launch system_bringup provider_mapping.launch.py \
  provider_manifest:=/mnt/d/slam/zkyd_mola/system_bringup/config/providers/fastlio2.yaml \
  robot_profile:=/mnt/d/slam/zkyd_mola/system_bringup/config/robots/differential.yaml \
  use_sim_time:=false \
  autostart:=true \
  lidar_topic:=/livox/lidar \
  imu_topic:=/livox/imu \
  output_dir:=/home/bernardx526/zkyd_mola_ws/artifacts/mapping
```

常用参数：

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `provider_manifest` | FAST-LIO2 manifest | mapping Provider |
| `robot_profile` | differential profile | 机器人配置 |
| `use_sim_time` | `false` | bag/仿真使用 ROS time |
| `bag_path` | 空 | 可选 bag 路径 |
| `output_dir` | workspace artifacts/mapping | 地图输出目录 |
| `autostart` | `true` | 自动配置和激活生命周期 |
| `lidar_topic` | `/livox/lidar` | 原始点云 topic |
| `imu_topic` | `/livox/imu` | IMU topic |
| `ordered_lidar_topic` | `/zkyd_mola/lidar_ordered` | 时间排序后的点云 |
| `lidar_reorder_window_ms` | `0.0` | 点云重排窗口 |
| `lidar_ordering_queue_depth` | `100` | 重排队列深度 |
| `publish_sensor_static_tf` | `true` | 是否按 Profile 发布传感器静态 TF |
| `loop_max_fitness` | `0.35` | 回环配准 fitness 上限 |
| `loop_min_overlap` | `0.30` | 回环 overlap 下限 |
| `plugin_deadline_ms` | `1000` | 插件调用 deadline |

### 9.2 bag 建图

```bash
ros2 launch system_bringup provider_mapping.launch.py \
  use_sim_time:=true \
  bag_path:=/absolute/path/to/bag \
  autostart:=true \
  output_dir:=/home/bernardx526/zkyd_mola_ws/artifacts/bag-map
```

MID-360 bag 正式验收应使用第 15 节的验证脚本，而不是只看节点是否启动。

---

## 10. 保存和加载地图

地图服务约束：

- `/slam/save_map`：节点已配置且存在完整 live/loaded snapshot 时可用；
- `/slam/load_map`：仅允许 localization 模式且 `slam_node` 为 Inactive；
- `/slam/reset_session`：仅允许 Inactive；
- `/slam/set_initial_pose`：定位 bootstrap 使用；
- `preserve_loaded_map=true`：reset 时保留已加载地图；
- `preserve_loaded_map=false`：reset 时清除已加载地图。

archive 加载会校验：

- format version；
- 文件存在和非空；
- SHA-256；
- CSV/PCD/PGM/YAML 结构；
- frame 一致性；
- revision 和数量；
- 几何数据有效性。

只有全部通过后，才会事务性替换节点内的 loaded map。

地图格式详见 `docs/map-format.md`。

---

## 11. 启动定位

```bash
source /opt/ros/humble/setup.bash
source /home/bernardx526/zkyd_mola_ws/install/release/setup.bash

ros2 launch system_bringup localization.launch.py \
  map_yaml:=/absolute/path/to/archive/map.yaml \
  map_archive:=/absolute/path/to/archive \
  robot_profile:=/mnt/d/slam/zkyd_mola/system_bringup/config/robots/differential.yaml \
  provider_manifest:=/mnt/d/slam/zkyd_mola/system_bringup/config/providers/amcl.yaml \
  initial_x:=0.0 \
  initial_y:=0.0 \
  initial_yaw:=0.0 \
  initial_xy_variance:=0.25 \
  initial_yaw_variance:=0.0685 \
  autostart:=true
```

定位 bootstrap 严格按以下顺序执行：

1. 调用 `/slam/load_map`；
2. 调用 `/slam/set_initial_pose`；
3. 请求 `slam_node` lifecycle activate。

任何步骤失败：

- bootstrap 返回非零；
- `slam_node` 不进入 Active；
- Supervisor 不允许速度输出；
- 系统保持 fail-closed。

已实际验证不存在的 archive 会导致 `load_map` 被拒绝，bootstrap exit code 为 2，且不会出现 `SLAM input activated`。

---

## 12. 启动导航

### 12.1 单独启动 Nav2

```bash
ros2 launch system_bringup navigation.launch.py \
  nav2_params:=/mnt/d/slam/zkyd_mola/system_bringup/config/nav2_navfn_dwb.yaml \
  use_sim_time:=false \
  autostart:=true
```

切换为 Smac + RPP：

```bash
ros2 launch system_bringup navigation.launch.py \
  nav2_params:=/mnt/d/slam/zkyd_mola/system_bringup/config/nav2_smac_rpp.yaml \
  use_sim_time:=false \
  autostart:=true
```

### 12.2 启动完整定位导航系统

```bash
ros2 launch system_bringup autonomy.launch.py \
  map_yaml:=/absolute/path/to/archive/map.yaml \
  map_archive:=/absolute/path/to/archive \
  robot_profile:=/mnt/d/slam/zkyd_mola/system_bringup/config/robots/differential.yaml \
  localization_provider_manifest:=/mnt/d/slam/zkyd_mola/system_bringup/config/providers/amcl.yaml \
  nav2_params:=/mnt/d/slam/zkyd_mola/system_bringup/config/nav2_navfn_dwb.yaml \
  initial_x:=0.0 \
  initial_y:=0.0 \
  initial_yaw:=0.0 \
  autostart:=true
```

建议首次接入机器人时先使用：

```bash
autostart:=false
```

逐个确认 frame、topic、地图和生命周期后，再启用自动激活。

---

## 13. 如何适配新机器人

建议按以下顺序进行，禁止直接复制默认 Profile 后带着 identity 外参上车运行。

### 第一步：创建 Robot Profile

复制最接近的模板：

```bash
cp system_bringup/config/robots/differential.yaml \
   system_bringup/config/robots/my_robot.yaml
```

必须修改：

- `robot.id`；
- frame 名称；
- footprint；
- 最大速度和加速度；
- 传感器 topic；
- lidar/imu 实测外参；
- 传感器类型；
- CPU/内存预算；
- 阿克曼车最小转弯半径。

### 第二步：校验 Profile

```bash
ros2 run robot_profile validate_robot_profile \
  /mnt/d/slam/zkyd_mola/system_bringup/config/robots/my_robot.yaml
```

### 第三步：校验 Profile 与 Provider

```bash
ros2 run robot_profile validate_system_profile \
  /mnt/d/slam/zkyd_mola/system_bringup/config/robots/my_robot.yaml \
  /mnt/d/slam/zkyd_mola/system_bringup/config/providers/fastlio2.yaml \
  --mode mapping
```

### 第四步：选择 Nav2 参数

- 差速：从 `nav2_differential.yaml` 开始；
- 阿克曼：从 `nav2_ackermann.yaml` 开始；
- 全向：从 `nav2_omnidirectional.yaml` 开始。

然后根据真实 footprint、速度、加速度、转弯半径和激光盲区调参。

### 第五步：静态运行

- 架起驱动轮或断开动力；
- `autostart:=false`；
- 核对 `/tf`、`/tf_static`；
- 核对点云和 IMU frame；
- 核对里程计方向和单位；
- 确认 `/cmd_vel` 没有 Nav2 publisher；
- 确认 Supervisor 未满足条件时持续输出零速度。

### 第六步：低速封闭场地验收

逐步验证：

1. 直线和原地旋转；
2. 急停；
3. 定位丢失停车；
4. Provider 进程崩溃停车；
5. 网络/DDS 延迟；
6. 障碍物和局部规划；
7. 长时间运行和资源占用。

---

## 14. 如何接入新的建图或定位算法

### 14.1 首选：编写 Provider adapter

适用于已有 ROS 节点。步骤：

1. 确认算法输入和输出 topic；
2. 创建独立 adapter package；
3. 将算法输出转换为 Provider Frame/Localization/RuntimeStatus；
4. 禁止算法或 adapter 发布 canonical `map -> odom`；
5. 实现 Provider info、health 和 session reset；
6. 填写 Provider manifest；
7. 声明 capabilities 和 required robot capabilities；
8. 添加 contract tests；
9. 添加 Provider crash/restart 测试；
10. 用固定 rosbag 生成性能和恢复报告。

### 14.2 原生 Provider

如果算法由本项目新开发，建议直接实现 Provider V2，manifest 设置：

```yaml
provider:
  id: my_provider
  mode: mapping
  namespace: /slam/providers/my_provider
  algorithm:
    package: my_provider_pkg
    executable: my_provider_node
    lifecycle: true
  adapter:
    enabled: false
  capabilities:
    - pose
    - odometry
    - map_output
    - save_map
    - session_reset
    - health
```

Localization Provider 至少需要：

```text
pose
odometry
localization_pose
session_reset
health
```

Mapping Provider 至少需要：

```text
pose
odometry
map_output
save_map
session_reset
health
```

第三方接入材料位于 `third_party/` 和 Provider contract tests 中。

### 14.3 切换方式

当前支持：

```text
修改 manifest/YAML -> 停止当前 launch -> 启动新组合
```

当前不支持：

- 运行中无缝迁移 Provider 状态；
- 两个 mapping Provider 同时争用 canonical authority；
- 未经 Supervisor 的导航速度直通；
- 不重启 Nav2 的 planner/controller 组合热切换。

---

## 15. 测试、门禁和验收

### 15.1 快速静态和契约门禁

先 source 已构建的 ROS overlay：

```bash
source /opt/ros/humble/setup.bash
source /home/bernardx526/zkyd_mola_ws/install/release/setup.bash
cd /mnt/d/slam/zkyd_mola
bash scripts/run_contract_tests.sh
```

该脚本会：

- 分别运行 Robot Profile tests；
- 分别运行 Localization Provider tests；
- 分别运行 System Supervisor tests；
- 分别运行 Provider Compat tests；
- 运行四层 launch 和 gate tests；
- py_compile 四层 Python 模块和 launch；
- 校验 differential + FAST-LIO2 mapping 组合；
- 校验 differential + AMCL localization 组合。

各 ament_python package 的测试目录都叫顶层 `test`，因此必须分开运行 pytest，不能合并成一个 pytest 进程。

### 15.2 Colcon tests

```bash
cd /home/bernardx526/zkyd_mola_ws
source /opt/ros/humble/setup.bash
source install/release/setup.bash

colcon test \
  --build-base build/release \
  --install-base install/release \
  --log-base log/release-test \
  --event-handlers console_direct+

colcon test-result \
  --test-result-base build/release \
  --verbose
```

本次选定包验证结果：

```text
22 test targets
0 errors
0 failures
0 skipped
```

### 15.3 Launch 参数静态检查

```bash
ros2 launch system_bringup provider_mapping.launch.py --show-args
ros2 launch system_bringup localization.launch.py --show-args
ros2 launch system_bringup navigation.launch.py --show-args
ros2 launch system_bringup autonomy.launch.py --show-args
```

### 15.4 MID-360 bag 验收

```bash
bash scripts/run_mid360_bag_validation.sh \
  --bag /absolute/path/to/mid360_bag \
  --playback-rate 0.5 \
  --fresh
```

注意：当前脚本仍使用固定 workspace/install/artifact 默认路径，正式 CI 化前需要完成路径参数化。当前没有证据证明 MID-360 bag 已通过最终指标。

### 15.5 Performance gate

```bash
bash scripts/run_performance_gate.sh \
  /absolute/path/to/performance-report.json
```

报告缺失必需字段时门禁直接失败，不允许把“没有测量”当作“通过”。

### 15.6 Recovery gate

```bash
bash scripts/run_recovery_gate.sh \
  /absolute/path/to/recovery-report.json
```

恢复报告至少需要覆盖：

- Provider restart；
- single TF authority；
- TF freshness；
- localization loss stop latency。

### 15.7 CI

GitHub Actions 位于 `.github/workflows/ci.yml`，包括：

- rosdep；
- Python/static contract checks；
- ROS 2 build；
- colcon tests；
- contract gate。

Dockerfile 和 devcontainer 已提供，但当前本地 WSL 没有可用 Docker CLI，因此尚未完成本机 Docker image 实际构建证明。

---

## 16. 已完成事项

### 16.1 核心 SLAM

- [x] C++17 稳定值类型和状态契约；
- [x] `KeyframeId` 与纳秒时间戳分离；
- [x] 生命周期和事务配置；
- [x] 水位线乱序处理；
- [x] 有界队列和 worker 隔离；
- [x] GTSAM pose graph backend；
- [x] ScanContext 回环候选；
- [x] Open3D GICP 几何验证；
- [x] 优化轨迹驱动的体素地图；
- [x] occupancy projection；
- [x] 地图 archive、hash、版本和一致性校验；
- [x] pluginlib 动态加载基础。

### 16.2 四层架构

- [x] Robot Profile package；
- [x] canonical frame bindings；
- [x] 传感器静态 TF；
- [x] mapping Provider manifest；
- [x] localization Provider manifest；
- [x] adapter Provider 路径；
- [x] native Provider 路径；
- [x] Provider V1/V2；
- [x] V2 → V1 bridge；
- [x] FAST-LIO2 Provider adapter；
- [x] AMCL localization Provider；
- [x] localization bootstrap fail-closed；
- [x] system_supervisor；
- [x] Nav2 `/cmd_vel_nav` 安全隔离；
- [x] autonomy 四层组合 launch。

### 16.3 P0 闭合

- [x] localization callback 接入 `slam_node`；
- [x] loaded map 和 initial pose 门禁；
- [x] localization 实时 pose 不被 archive 末帧覆盖；
- [x] `slam_node` 独占 `map -> odom`；
- [x] AMCL `tf_broadcast=false`；
- [x] bootstrap 严格按 load map、initial pose、activate 执行；
- [x] bootstrap 任一步失败不激活；
- [x] Provider 由 manifest 选择；
- [x] Robot Profile 前置能力校验；
- [x] Nav2 不直接发布 `/cmd_vel`；
- [x] Supervisor fail-closed。

### 16.4 P1 闭合

- [x] Provider Frame/Localization/RuntimeStatus V2；
- [x] V1 冻结接口；
- [x] robot namespace 和 sensor identity；
- [x] calibration revision；
- [x] clock health/offset；
- [x] mode capability graph；
- [x] 外部 Provider 公共契约；
- [x] adapter/native 两种 Provider 模式；
- [x] third-party contract kit。

### 16.5 P2 闭合

- [x] GitHub Actions；
- [x] ROS Humble Dockerfile；
- [x] devcontainer；
- [x] contract/performance/recovery gates；
- [x] Provider restart、TF authority/freshness、停车延迟报告字段；
- [x] 四层 launch 静态测试；
- [x] Provider V1/V2 接口测试；
- [x] YAML/XML/shell/Python 静态检查；
- [x] Python 安装包排除顶层 `test`；
- [x] contract gate 分进程运行同名测试包。

完整关闭记录见 `docs/verification/p0-p2-closure.md`。

---

## 17. 待完成事项

以下事项按“必须完成才能上车”“正式发布前”“中长期增强”分类。

### 17.1 P0：目标机器人上车前必须完成

这些不是可选优化，而是真机安全和有效性前置条件。

- [ ] 测量并填写每台机器人的 lidar/imu 外参，移除 identity 占位值；
- [ ] 核对真实 `base_link`、`odom`、传感器 frame 和 topic；
- [ ] 标定 IMU 轴向、时间同步和噪声参数；
- [ ] 确认底盘驱动只订阅 Supervisor `/cmd_vel`；
- [ ] 验证急停链路独立于 ROS 软件；
- [ ] 使用真实配套 `map.yaml` + MOLA archive 完成定位正向启动；
- [ ] 验证初始位姿错误、地图损坏和 frame 不一致时拒绝激活；
- [ ] 测量定位丢失到实体底盘停止的端到端时间；
- [ ] 在封闭场地完成低速差速/阿克曼/全向运动学验证；
- [ ] 验证 Supervisor 重启、SLAM 重启和 Nav2 重启时底盘保持安全。

### 17.2 P1：算法可替换性正式验收

- [ ] 再接入至少一个非 FAST-LIO2 mapping Provider，证明建图算法可替换性；
- [ ] 再接入至少一个非 AMCL localization Provider，证明定位算法可替换性；
- [ ] 为原生 Provider 路径增加真实进程级 launch test；
- [ ] 验证 Provider V2 的多机器人 namespace 隔离；
- [ ] 验证多传感器 ID、标定 revision 更新和 clock health 降级；
- [ ] 定义 Provider 版本协商、兼容窗口和废弃策略；
- [ ] 补充第三方 Provider 示例仓库或最小模板；
- [ ] 明确算法切换时是否保留、转换或丢弃 session/map 状态。

### 17.3 P2：性能、恢复和发布工程

- [ ] 跑固定 MID-360 rosbag，并提交可复现 `report.json`；
- [ ] 在 X30、M20 或目标计算平台记录 CPU/RAM/温度；
- [ ] 实测 Provider crash/restart 时间；
- [ ] 在真实 DDS/网络条件下记录 TF 最大年龄；
- [ ] 生成 localization-loss stop latency 报告；
- [ ] 给 performance/recovery report 建立版本化基线；
- [ ] 在有 Docker 的 runner 上实际构建 Dockerfile；
- [ ] 在干净环境运行仓库全 package build/test；
- [ ] 将 bag、performance 和 recovery gates 接入 CI artifact；
- [ ] 参数化 `run_mid360_bag_validation.sh` 的 workspace、install 和 artifact 路径；
- [ ] 参数化 `setup_wsl_workspace.sh` 的源码路径；
- [ ] 统一 Phase A～E 旧文档与当前四层架构状态，减少过时说明；
- [ ] 增加发布版本、changelog 和回滚流程；
- [ ] 固化真机配置，禁止生产环境直接使用 generic Profile。

### 17.4 导航调优

- [ ] 为每种底盘分别确定 planner/controller 默认组合；
- [ ] 根据真实 footprint 调整 inflation 和 collision checker；
- [ ] 标定速度、加速度和 jerk 限制；
- [ ] 调整恢复行为和 BT；
- [ ] 验证窄通道、动态障碍、坡道和低纹理环境；
- [ ] 验证 localization 短暂抖动时不会反复启停；
- [ ] 验证目标点取消、抢占和任务恢复；
- [ ] 增加路径质量、到达率和任务时间指标。

### 17.5 可观测性和运维

- [ ] 将 Provider、SLAM、Supervisor、Nav2 状态汇总到统一 diagnostics；
- [ ] 增加 rosbag 自动触发和故障前后环形缓存；
- [ ] 增加地图版本、机器人配置版本和算法版本上报；
- [ ] 增加运行时指标导出；
- [ ] 增加故障码和现场排障手册；
- [ ] 增加 map/archive 发布、审批和回滚流程。

---

## 18. 推荐后续执行顺序

### 里程碑 1：建立可重复的离线基线

目标：先让同一 rosbag 每次运行都产生可比较结果。

1. 固定 MID-360 bag 和 SHA-256；
2. 参数化 bag validation 脚本；
3. 在干净 workspace 构建；
4. 运行 mapping；
5. 保存 map/archive；
6. 运行 performance/recovery gate；
7. 把报告和日志作为 CI artifact；
8. 定义可接受阈值和回归规则。

完成标准：同一 commit、同一 bag、同一配置可重复生成一致报告。

### 里程碑 2：定位正向闭环

目标：证明保存的地图可以可靠用于再次定位。

1. 使用 mapping 保存配套 archive；
2. 使用 archive 中的 `map.yaml` 启动 localization；
3. 设置正确和错误的初始位姿；
4. 验证重定位、丢失和恢复；
5. 验证 `map -> odom` 单 authority；
6. 记录定位精度、恢复时间和 TF freshness。

完成标准：真实 archive 正向启动、重定位和故障关闭均有报告。

### 里程碑 3：第二套算法接入

目标：用事实证明接口不是只为 FAST-LIO2/AMCL 定制。

建议至少完成：

- 一个新的 mapping Provider；
- 一个新的 localization Provider；
- 一个原生 Provider，不使用 adapter；
- 对相同 bag 运行 contract/performance/recovery gates。

完成标准：只修改 manifest/YAML 即可切换，并且核心和 Supervisor 无代码改动。

### 里程碑 4：目标机器人低速安全验收

目标：在真实底盘上证明失效时能够停车。

1. 完成传感器和底盘标定；
2. 设置真实 Robot Profile；
3. 架空轮测试；
4. 低速封闭场地测试；
5. 注入 localization loss；
6. kill Provider；
7. 模拟 TF stale 和 map stale；
8. 测量实体停车延迟；
9. 验证硬件急停。

完成标准：所有安全故障都能稳定 fail-closed，指标有可追溯报告。

### 里程碑 5：导航场景和长稳测试

目标：从“能启动”提升到“能长期执行任务”。

- 8 小时以上运行；
- 重复任务到达率；
- CPU/RAM/温度；
- 地图漂移和定位漂移；
- 动态障碍；
- 网络抖动；
- 进程重启；
- 地图版本切换；
- 日志和故障恢复。

---

## 19. 当前验证证据

截至 2026-08-19：

- 9 个关键 ROS package 增量构建成功；
- 最终选定包 22 个 test targets，0 errors、0 failures；
- Robot Profile：5 passed；
- Localization Provider：3 passed；
- System Supervisor：5 passed；
- Provider Compat：5 passed；
- 四层 launch + gates：7 passed；
- contract gate 已实测完整通过；
- mapping、localization、navigation、autonomy `--show-args` 成功；
- mapping 和 autonomy 进程图 smoke test 成功；
- localization bootstrap 失败路径已验证；
- ROS graph 已验证 Nav2 不发布 `/cmd_vel`；
- `git diff --check` 已通过。

尚无证据支持以下声明：

- MID-360 bag 已达到质量指标；
- 真机 CPU/RAM 已达标；
- Provider crash/restart latency 已达标；
- localization loss 到实体停车小于某个目标值；
- 真实配套 archive 的 localization 正向验收已完成；
- Docker image 已实际构建；
- 仓库所有可选包、所有算法组合和所有硬件平台均已通过。

---

## 20. 常见问题

### 20.1 为什么 `colcon` 找不到仓库内 package？

仓库根有 `COLCON_IGNORE`。使用 workspace setup 脚本创建的 `zkyd_mola_packages` mirror，或者显式指定 package-bearing 目录。

### 20.2 为什么不允许 Provider 发布 `map -> odom`？

多个算法同时发布同一 canonical TF 会产生跳变、双 authority 和不可诊断行为。Provider 提交位姿，由 `slam_node` 统一发布。

### 20.3 为什么 Nav2 不直接输出 `/cmd_vel`？

定位或地图异常时，Nav2 本身不一定知道全局 SLAM 状态。Supervisor 必须能够在单一位置阻断速度。

### 20.4 为什么定位需要 `map.yaml` 和 archive 两份输入？

Nav2 map_server 使用 2D occupancy map，`slam_node` 需要完整 archive、轨迹和 3D 信息。两者必须来自同一保存事务。

### 20.5 可以运行中切换算法吗？

目前不可以无缝热切换。当前设计是修改配置后停止并重新启动相关组合。热切换需要额外解决状态迁移、TF authority、旧消息隔离、地图兼容和速度安全问题。

### 20.6 默认外参可以直接上车吗？

不可以。generic Profile 中可能存在 identity 占位值，必须替换为实测外参。

### 20.7 为什么多个 Python 测试目录不能放在一个 pytest 命令中？

多个 ament_python package 都使用顶层 `test` 包和相同测试文件名，单进程收集会发生 Python module ImportMismatchError。CI 和 contract 脚本均已改为分进程运行。

---

## 21. 相关文档

- `docs/architecture/four-layer.md`：四层架构；
- `docs/verification/p0-p2-closure.md`：P0～P2 软件关闭记录；
- `docs/core-api.md`：核心 API；
- `docs/core-architecture.md`：核心架构；
- `docs/plugin-authoring.md`：插件开发；
- `docs/map-format.md`：地图 archive 格式；
- `docs/run-mapping.md`：FAST-LIO2 + MID-360 建图；
- `docs/dependencies.md`：依赖边界；
- `docs/validation/phase-a-report.md`：Phase A 验证；
- `docs/validation/phase-b-report.md`：Phase B 验证；
- `docs/superpowers/`：历史设计和实施计划。

---

## 22. 发布判断

当前项目可以描述为：

> 四层模块化 SLAM/定位/Nav2 软件架构已经落地，现有 P0～P2 软件问题已闭合，关键包构建和自动化测试通过，算法具备通过配置和 Provider 契约切换的基础。

当前项目还不能描述为：

> 已经完成所有机器人、所有算法、所有场景的生产级验收。

只有完成第 17、18 节中对应机器人和场景的现场证据后，才能进入正式发布判断。
