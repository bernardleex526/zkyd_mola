# 修复与验收状态（2026-09-09）

目标仍是多机器人、多外参、可替换激光 SLAM/定位算法、PGO/ScanContext/HBA 扩展接口、Nav2 规划控制插件，以及 WSL 中建图和完整导航仿真通过。**当前未完成最终验收。**

## 已实施的修复

- 静态地图采用 transient-local 订阅，不再将静态地图年龄作为心跳超时。
- TF 新鲜度跟踪真实时间戳进展；安全停车 timer 使用 steady clock，/clock 停止后仍能发出零速度。
- Supervisor 按机器人速度/转弯半径约束输出，拒绝非有限速度。
- Profile 向导航与 Supervisor 传递 frame、footprint 和运动限制；全向 AMCL 使用 OmniMotionModel，第三方模型保留；未明确提供导航覆盖配置时保留 provider 自有调参。
- DWB 补齐 max_speed_xy、减速度和 critic 参数。
- 点云桥接器显式转换绝对/相对逐点时间，支持字节序与行填充，保留 ring；拒绝畸形消息、float32 溢出及输入输出话题别名闭环。
- Engine 统一 stop 清理路径，超时 projection 不再并发 stop；插件错误绑定配置实例名，apiVersion 异常转为 Status。
- 测试生命周期状态从 GetState 服务核实，不用异步历史事件推断最终状态；测试 domain 由 CTest 固定分配，不再按 PID 随机选择。
- CI 在消息接口构建后运行 Python 契约测试，并包含测试插件包。
- 仿真 world 包含地面与光源，不依赖缺失的 Gazebo 内置模型下载。

- 非零外参：适配器转换基座位姿、速度和协方差，host 统一点云坐标；Profile 与旧启动入口均绑定 FAST-LIO IMU←lidar 标定。地图避免二次变换，配置拒绝给 base 设置其他父帧。
- 真实 provider/host 进程验证 1 米偏移、90° 旋转和自定义坐标系下的地图点、里程计、协方差。新增测试使用匹配的传感器 QoS；生命周期响应丢失时通过 GetState 核实，不重复发送状态变更。

- 投影栅格默认 unknown，仅有效高度回波标记 occupied；两个回归测试覆盖回波间未知区域及高度过滤不产生空闲证据。

- Core API 升为 2，所有 22 个包重编译；旧版 manifest 拒绝加载，ROS ProviderFrameV1 消息结构保持不变。source 显式配置 observation_origin_in_cloud，FAST-LIO 绑定 IMU←lidar；聚合点云默认不清空。
- 地图快照保留同一优化 revision 的不可变观测批次；DDA 用连续坐标遍历栅格，障碍优先并阻止穿透。变换溢出保留旧快照，栅格大小有分配上限。ROS 进程测试验证非零外参下的预期 free/unknown 单元。

- 完成公开 FAST-LIO Avia 示例真实回放，检查器通过且自然关闭退出码 0；但轨迹可视化暴露 PGO 变形，发现里程计单位信息矩阵与回环权重不一致，最终建图验收仍未通过。见 [真实回放记录](real-bag-replay.md)。

## 当前证据与限制

- WSL 的 /tmp 曾在中断后清理。本轮从固定提交 02ba039 与保留的修复脚本恢复，重新构建 22 个 ROS 包，工作区改为 /var/tmp/codex-slam-audit-20260908，源代码另备份在 Windows outputs/fix-checkpoint.tar.gz。
- 核心 CTest：76/76 通过。
- Supervisor：13 项通过，含真实 ROS 中 late map subscriber、断 TF、暂停 /clock 后无输入仍停车、恢复 TF 和无效地图。
- 生命周期测试重复 5 次通过；输出链测试以 GetState 核实后重复 5 次通过。
- 当前完整 colcon 汇总：288 tests、0 errors、0 failures、1 skipped。五个 Python 包现通过 tests_require 显式启用 pytest，实际收集 14/7/3/5/13 项。本轮日志为 /var/tmp/codex-slam-audit-20260908/observation-final-test-log（完整回归）及 observation-api-test-log（新增旧 API 拒绝测试）；聚合计数不等同独立场景数。跳过项是当前工作区未提供 Livox vendor 源码目录的发现检查，Livox 消息依赖仍复用本机安装，不能据此声称干净环境依赖验收完成。
- 本地 45 秒、192-ring PointCloud2 bag 的逐点时间修正后，产生 28 个关键帧、12 个回环候选，但 0 个接受回环，首尾距离约 110.718 m；无真值，不能当作 ATE，也未通过建图验收。
- 上一轮修复仿真地面后，隔离 NavFn/DWB 的单目标到点成功；这不等于完整仓库的 SLAM/定位/Supervisor/Nav2 链通过。本轮恢复后还需重建完整仿真并再次运行。

## 尚需完成（不能用局部测试替代）

1. 已完成非零外参数学与真实节点验证；仍需在具有可靠标定的公开数据和完整机器人仿真中验证。
2. 已接通单扫描观测起点→PGO 修订地图→射线投影→ROS 栅格：观察到的射线路径可标 free，障碍优先，其他区域 unknown。仍需在真实 bag 和导航闭环中验证密度、地面/障碍高度带及运行开销；当前为平地 2D 切片语义。
3. 继续定位真实回放前端轨迹与回环拒绝原因；增加具有可核实来源/标定/真值的公开数据测试。
4. 完整建图→保存/加载→定位→Supervisor→Nav2→Gazebo 底盘多目标闭环，验证唯一 TF/map/cmd_vel 权限及断源停车恢复。
5. 验证不同运动学/机器人 profile 与全局、局部规划器替换；完整接入传感器/odom/URDF 的启动链。
6. 明确可组合的 HBA 精修输入/输出、revision、取消/回退接口；保留真实 PGO/ScanContext/GICP 插件能力，不靠空类宣称完成。
7. 消除全历史点云深复制、重复快照开销及剩余无消费者状态，重测长序列资源开销。
8. 完成全套构建、测试、复审和可移植复现流程；依赖锁定和脚本路径不能继续依赖原作者机器。

当前为阶段性源码检查点；未部署到机器人，未推送远端，未将目标标为完成。
