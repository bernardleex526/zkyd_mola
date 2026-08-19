# 四层可替换 SLAM/导航架构

## 1. Robot Profile

`robot_profile` 严格校验机器人 ID、命名空间、canonical frames、运动学、footprint、速度/加速度限制、传感器和算力预算，并在 `/robot/profile` transient-local 发布标准化能力集合。传感器外参可由 profile 发布静态 TF；frame bindings 会将 profile 中的 map/odom/base/lidar/imu 帧注入算法、adapter 与 `slam_node`。

## 2. SLAM / Localization Provider

完整算法运行在独立进程，通过 Provider V1/V2 契约输出。Provider manifest 决定算法 package/executable、adapter、namespace、参数文件、remapping、能力和机器人前置条件。公共 launch 不再固定 FAST-LIO2 或 AMCL 的 adapter。Provider 禁止发布 canonical TF。

- mapping 示例：`config/providers/fastlio2.yaml`
- localization 示例：`config/providers/amcl.yaml`
- manifest 可选择 adapter，也可令满足公共 Provider endpoints 的算法以 `adapter.enabled=false` 原生接入。
- V2 扩展 robot namespace、sensor identity/type、calibration revision 和 clock health；`provider_compat` 提供 V2 到冻结 V1 的兼容桥。

## 3. SLAM/System Supervisor

`system_supervisor` 是 Nav2 到底盘之间唯一速度出口。只有同时满足以下条件才转发 `/cmd_vel_nav` 到 `/cmd_vel`：

- `/slam/status` 新鲜、Active、Localization、Healthy；
- `/slam/pose` 新鲜；
- `map -> base_link` TF 可查询且新鲜；
- `/map` 有效且新鲜。

任一条件失败即 fail-closed，并周期发布零速度和 `/system/safety_state`。恢复后不会重放旧速度命令。

## 4. Navigation Provider / Nav2

Nav2 保持原生插件架构，`navigation.launch.py` 强制将 Nav2 `/cmd_vel` remap 到 `/cmd_vel_nav`。至少提供：

- `nav2_navfn_dwb.yaml`: NavFn + DWB；
- `nav2_smac_rpp.yaml`: Smac Hybrid + Regulated Pure Pursuit。

不同机器人通过 Robot Profile + Provider manifest + Nav2 YAML 切换，不修改 SLAM 核心或 Supervisor。定位启动由 fail-closed bootstrap 串行完成 archive 加载、初始位姿提交和 `slam_node` 激活。

## TF 与地图权威

- `slam_node` 独占 canonical `map -> odom`；里程计来源维护 `odom -> base_link`，同一 child 不允许双 authority。
- mapping Provider 提交帧/位姿，不发布全局 canonical TF。
- localization Provider 提交原子配对的 map pose 与 odom pose；`slam_node` 计算 `T_map_odom = T_map_base * inverse(T_odom_base)`。
- Nav2 map_server 和 `slam_node` 必须加载同一次保存产生的 `map.yaml` / archive。

