# P0-P2 关闭记录（软件范围）

日期：2026-08-19

## P0

- 定位 callback 已接入 `slam_node`，并加入 loaded-map、initial-pose、canonical frame/pose/covariance 门禁。
- localization 实时 pose 不再被 archive 末帧覆盖，`slam_node` 计算并独占 `map -> odom`。
- 新增 AMCL Provider adapter；AMCL `tf_broadcast=false`。
- localization bootstrap 严格按“加载 archive -> 设置初始位姿 -> 激活 slam_node”执行；任一步失败均以非零退出且不激活 localization。
- mapping/localization Provider 由 manifest 选择；Robot Profile 在启动前校验 Provider 能力前置条件，并将 map/odom/base/lidar/imu 帧绑定贯穿算法、adapter 与 `slam_node`。
- Nav2 输出必须经过 fail-closed Supervisor；ROS graph 实测 `/cmd_vel` 无 Nav2 publisher，Nav2 publisher 仅位于 `/cmd_vel_nav`。

## P1

- 新增 Provider Frame/Localization/RuntimeStatus V2，保留 V1 冻结形状。
- V2 增加 robot namespace、sensor ID/type、calibration revision、clock health/offset。
- 新增 V2 -> V1 bridge，clock health 异常会降级 V1 health。
- 新增按 mode 的 capability graph；外部 Provider 只需满足公共契约，不要求实现内部六类 pluginlib role。
- mapping launch 同时支持“算法 + adapter”和原生 Provider（`adapter.enabled=false`）路径。
- 新增第三方 Provider contract kit。

## P2

- 新增 GitHub Actions、ROS Humble Dockerfile 与 devcontainer。
- 新增 contract、performance、recovery gates；性能/恢复报告缺字段时严格失败。
- 新增 provider restart、single TF authority、TF freshness、localization-loss stop latency 的报告门禁字段。
- 新增四层 launch 静态契约测试、Provider V2 接口测试、shell/YAML/XML 静态检查。
- Python 包不再把通用顶层 `test` 包安装进运行环境，避免不同 ament_python 包之间命名冲突。
- contract gate 将各 ament_python 包测试拆分为独立 pytest 进程，并通过 os2 run 调用系统 Profile 校验器，避免 source-tree 顶层 	est 模块冲突。

## 2026-08-19 软件验证证据

- 最终增量构建：9 packages finished（`slam_interfaces`、`provider_source`、`slam_node`、`fastlio2_adapter`、四层 Python 包与 `system_bringup`）。
- 最终选定包测试：22 test targets，0 errors，0 failures；接口用例包含 14 个 Provider V1/V2 测试。
- 显式 Python 测试：robot profile 5、localization provider 3、supervisor 5、provider compat 5、四层/gates 7，全部通过。
- mapping、localization、navigation、autonomy 的 `--show-args` 全部成功。
- mapping 与 autonomy 进程图 smoke test 成功。
- 使用有效 Nav2 map 和不存在的 MOLA archive 验证 bootstrap：`load_map` 被拒绝、bootstrap exit code 2，日志中没有 `SLAM input activated`。
- Docker CLI 在当前 WSL 不可用，因此未执行 Docker image 实际构建。

## 尚需现场证据

软件实现完成不等于特定机器人验收完成。以下项目必须在目标机器或固定 rosbag 上生成报告，再执行 performance/recovery gate：

- MID-360 bag 回放质量、回环与地图指标；
- 目标 CPU/RAM 上限；
- Provider 进程真实 crash/restart 时间；
- DDS/网络条件下 TF 最大年龄；
- 定位丢失到实体底盘停止的端到端时间；
- 使用真实配套 `map.yaml` 与 MOLA archive 完成 localization 正向启动和重定位验证；
- Dockerfile 在启用 Docker/CI runner 的环境中完成镜像构建。

在没有这些报告前，不应宣称“真机已验收”。
