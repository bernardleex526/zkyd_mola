# ZKYD MOLA 地图归档格式

## 概述

`/slam/save_map` 将一个 revision 一致的 SLAM snapshot 保存为目录。当前格式版本为
`1`，目录固定包含以下五个非空文件：

| 文件 | 内容 | 外部兼容性 |
| --- | --- | --- |
| `map.pcd` | 带 intensity 的三维全局点云 | PCD 0.7 ASCII |
| `map.pgm` | 二维占用栅格 | PGM P5，Nav2/map_server 行序 |
| `map.yaml` | 分辨率、二维原点与阈值 | ROS 2 map_server YAML |
| `trajectory.csv` | 优化轨迹与对应里程计位姿 | UTF-8 CSV |
| `session.json` | 版本、frame、revision、插件、计数和 SHA-256 | ZKYD MOLA format v1 |

Save/Load 请求中的路径必须是绝对目录路径。格式面向 Linux/WSL；归档目录建议放在
Linux 文件系统中，例如 `/home/bernardx526/zkyd_mola_ws/artifacts/maps/...`。

## 原子保存

保存过程不会逐个覆盖目标文件：

1. 在目标的父目录创建唯一 staging 目录；
2. 写入四个 payload，并逐文件 `fsync`；
3. 计算 SHA-256，最后写入并 `fsync` `session.json`；
4. `fsync` staging 目录；
5. 新归档用同目录 rename 安装；已有归档使用 Linux
   `renameat2(RENAME_EXCHANGE)` 一次交换新旧目录；
6. `fsync` 父目录后删除旧目录。

输入 snapshot 无效、文件写入失败、hash 失败或目录交换失败时，原有目标目录保持可加载。

## revision 与 frame 约束

归档只接受一个完整、稳定的 snapshot：

- trajectory、3D map、2D occupancy revision 必须相同且非零；
- `SessionState` 中的 trajectory/map revision 必须与 payload 相同；
- trajectory 必须恰好包含每个已提交关键帧；
- 3D map 和 occupancy frame 必须等于 manifest 的 `frames.map`；
- canonical `map`、`odom`、`base` 名称非空且互不相同；
- 点云必须非空且全部有限；occupancy cell 只能取 `-1` 或 `[0, 100]`。

引擎把尚未优化的新关键帧保留在工作图中，不会把它们混入上一 revision 的可保存
snapshot。新 revision 的 trajectory、frame 集、3D map 和 2D map 只会一起原子替换。

## `map.pcd`

字段顺序固定为：

```text
FIELDS x y z intensity
SIZE 4 4 4 4
TYPE F F F F
COUNT 1 1 1 1
DATA ascii
```

`WIDTH`、`POINTS` 与 `session.json.counts.map_points` 必须一致。

## `map.pgm` 与 `map.yaml`

PGM 为 8-bit P5：

- unknown `-1` 编码为 `205`；
- free `0` 编码为 `254`；
- occupied `100` 编码为 `0`；
- 中间值线性映射。

内部 OccupancyGrid 从最低 y 行开始；PGM 图像从最高 y 行开始，因此保存和加载均反转行序。
`map.yaml` 固定引用同目录 `map.pgm`，使用 `trinary` 模式、`negate: 0`、
`occupied_thresh: 0.65` 和 `free_thresh: 0.196`。完整 occupancy origin 仍保存在
`session.json`，YAML 使用 ROS map_server 所需的 `[x, y, yaw]`。

## `trajectory.csv`

每个关键帧一行，按源时间戳升序：

```text
keyframe_id,timestamp_ns,
map_tx,map_ty,map_tz,map_qw,map_qx,map_qy,map_qz,
odom_tx,odom_ty,odom_tz,odom_qw,odom_qx,odom_qy,odom_qz
```

四元数顺序固定为 `w,x,y,z`。时间戳单位为纳秒。

## `session.json`

顶层字段如下：

- `format_version`: 当前必须为 `1`；
- `frames`: `map`、`odom`、`base`、`lidar`、`imu`；
- `revisions`: trajectory/map revision；
- `plugins`: 保存时实际加载的六个 pluginlib class id；
- `parameters.values`: ROS 参数字符串摘要；
- `parameters.sha256`: 参数摘要 canonical JSON 的 SHA-256；
- `counts`: keyframe、constraint、map point、occupancy cell 数量；
- `session_state`: accepted/drop/loop 计数；
- `occupancy`: resolution、width、height 与完整 origin pose；
- `sha256`: `map.pcd`、`map.pgm`、`map.yaml`、`trajectory.csv` 的 SHA-256。

Load 先验证版本、所有 hash、文件非空、CSV/PCD/PGM/YAML 结构、计数、revision、frame
和几何数据；全部通过后才替换节点中的 loaded map。

## ROS 2 服务状态约束

- `/slam/save_map`：节点已配置且存在完整 live 或 loaded snapshot 时可用；
- `/slam/load_map`：只允许 `localization` 模式与 Lifecycle `Inactive`，并要求 archive
  canonical frame 与当前配置一致；
- `/slam/reset_session`：只允许 `Inactive`；`preserve_loaded_map=true` 保留已加载地图，
  `false` 同时清除它。

加载成功会清空旧运行 session。下一次 Activate 时，loaded Path、3D map、2D map 与
`map→odom` 会重新发布，并在 localization session 内保持地图 authority；reload 或
`ResetSession(preserve_loaded_map=false)` 才会替换或清除它。Mapping 模式不会隐式把
loaded revision 与新建图 revision 合并。
