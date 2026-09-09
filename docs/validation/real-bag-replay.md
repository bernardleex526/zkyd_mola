# 真实回放证据（2026-09-09）

## 公开 FAST-LIO Avia 示例

来源：[FAST-LIO 官方示例](https://github.com/hku-mars/FAST_LIO#41-livox-avia-rosbag)，文件 `2020-09-16-quick-shack.bag`，227829516 bytes，SHA-256 `05a56e75898f952766f136d1e5db64a35d202e990e3b1052558369d8384d7ffe`。
未发现真值。数据含 491 个 Livox 帧、9953 个 IMU 消息。使用标准 rosbags-convert 转换，驱动类型名改为 livox_ros_driver2，CDR 负载保持不变。原始存储时间为 Unix epoch，而 Header 为约 361 秒起的传感器时钟；回放副本按未修改 Header.stamp 排序和设置存储时间，避免 /clock 与测量时间不一致。删除 /rosout，未删除传感器消息。

使用固定 FastLIO 源码内 Avia 配置及 IMU←lidar `[0.04165,0.02326,-0.0284]`。0.5 倍速完成真实回放；清理复测的 validator 与 ros2 launch 退出码均为 0。检查器指标：

```json
{
  "harness_passed": true,
  "slam": {
    "keyframes": 141,
    "loop_candidates": 126,
    "loop_constraints": 67,
    "loop_registration_rejected": 59,
    "map_points": 223330,
    "map_revision": 77,
    "occupied_cells": 29282,
    "optimized_endpoint_error_m": 0.05986454566006301,
    "raw_endpoint_error_m": 0.1383708513725743,
    "trajectory_revision": 77
  },
  "tf": {
    "connected": true,
    "map_odom_authorities": [
      "slam_node"
    ],
    "max_age_ms": 400.0
  },
  "trajectory_statistics": {
    "odom": {
      "path_length_m": 6.811675830870783,
      "axis_span_m": [
        0.3865048015638247,
        0.3285378505185223,
        0.5879394329426811
      ]
    },
    "map": {
      "path_length_m": 28.10849660496449,
      "axis_span_m": [
        2.350155021561947,
        1.118061041893878,
        2.209715127097508
      ]
    }
  },
  "final_mapping_acceptance": false,
  "reason": "No ground truth; endpoint reduction alone does not establish map quality. PGO trajectory deformation needs investigation."
}
```

**现有检查器通过不等于最终建图验收通过。** 轨迹可视化显示 PGO 相对前端轨迹拉伸。当前 Engine 创建里程计边未设置 information，使用单位矩阵；GICP 回环信息矩阵来自配准点集，尺度不一致。下一步应修正里程计约束的不确定度、核对 GICP/GTSAM 切空间约定，并在同一数据上做前后比较，不能仅调整通过阈值。

## 本机 MID360 标记数据

`/home/bernardx526/bags`，266 秒原生 CustomMsg，无已验证公开来源或真值。329 个关键帧、83 个接受回环、361803 地图点；首尾距离 5.9088→4.5262 米。TF 最大年龄 600 ms，检查器未通过。二维投影及轨迹仍明显不适合据此宣称可导航。

首次两次包装脚本在 cleanup 自动关闭 launch 后又立即发送 SIGINT，造成 launch 重复关闭异常；节点各自正常退出。公开数据复测改为等待自然关闭，确认 launch 退出码 0。未将首次记录的 launch 退出码隐藏。

带 MoCap 真值的 [TIERS 数据](https://github.com/TIERS/multi_modal_lidar_dataset) 已找到，但当时 OneDrive 下载入口要求登录；尚未取得其数据，不作为验收证据。

## 复现位置与剩余要求

WSL 原始公开数据、转换副本、哈希记录：`/var/tmp/codex-slam-audit-20260908/public-data`。Windows 结果、地图、曲线及日志：`outputs/bag-replay-20260909`。转换和回放脚本已随该目录保存。它们仍属于本机实验脚本，通用 CLI 与依赖可移植性待完成。

目标仍未完成：带可靠精度度量的建图验收、完整定位/Supervisor/Nav2/Gazebo 多目标闭环、HBA 组合精修契约、性能/冗余代码清理及干净环境复现。
