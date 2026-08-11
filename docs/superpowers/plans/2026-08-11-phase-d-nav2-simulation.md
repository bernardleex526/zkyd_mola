# Phase D：Nav2、Navigation Supervisor 与确定性仿真实施计划

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task.

**Goal:** 在不接真机控制的前提下，实现可重复的二维导航闭环、两套 Nav2 插件组合、定位健康门控、安全归零和自动化验收。

**Architecture:** Nav2 使用原生 planner/controller/costmap/behavior 插件，不再包装算法。`navigation_supervisor` 是目标门控与故障停车层；`kinematic_simulator` 按固定步长积分 `cmd_vel`，发布 odom/TF/scan 并检测碰撞；测试专用 `GroundTruthLocalizationPlugin` 提供确定的 `map→odom`，不进入生产 mapping/localization 配置。

**Tech Stack:** ROS 2 Humble、Nav2 1.1.20、nav2_msgs、geometry/nav/sensor msgs、tf2_ros、rclcpp_lifecycle、launch_testing、Python 3。

**Depends on:** Phase C 完成；SLAM 输出和 canonical TF 契约稳定。

---

### Task 1：实现确定性运动学机器人仿真器

**Files:**

- Create: `nav/kinematic_simulator/CMakeLists.txt`
- Create: `nav/kinematic_simulator/package.xml`
- Create: `nav/kinematic_simulator/include/zkyd_mola/kinematic_simulator/simulator_node.hpp`
- Create: `nav/kinematic_simulator/include/zkyd_mola/kinematic_simulator/raycast.hpp`
- Create: `nav/kinematic_simulator/src/simulator_node.cpp`
- Create: `nav/kinematic_simulator/src/raycast.cpp`
- Create: `nav/kinematic_simulator/src/main.cpp`
- Create: `nav/kinematic_simulator/test/test_kinematics.cpp`
- Create: `nav/kinematic_simulator/test/test_raycast.cpp`
- Create: `nav/kinematic_simulator/test/test_collision.cpp`
- Create: `nav/kinematic_simulator/maps/office_test.pgm`
- Create: `nav/kinematic_simulator/maps/office_test.yaml`
- Create: `nav/kinematic_simulator/config/simulator.yaml`

- [ ] **Step 1: 写失败测试**

固定 20ms 步长，验证差速/轮式平面模型：

```text
x_next = x + v*cos(yaw)*dt
y_next = y + v*sin(yaw)*dt
yaw_next = normalize(yaw + omega*dt)
```

覆盖直线、原地旋转、弧线、速度/加速度限幅、固定 seed 噪声重放一致、360° raycast 距离、footprint 碰撞、碰撞后速度归零。测试不使用 wall clock。

- [ ] **Step 2: 实现节点**

订阅 `/cmd_vel`，发布 `/odom`、`/scan`、`/joint_states`、`odom→base_link` 和 `/sim/collision`。默认 v 限幅 0.8m/s、omega 1.2rad/s、线加速度 1.0m/s²、角加速度 2.0rad/s²。提供 reset pose service 和 fault injection 参数：冻结 odom、停止 TF、丢 scan、强制碰撞。

- [ ] **Step 3: 单测并提交**

```bash
source /opt/ros/humble/setup.bash
colcon build --base-paths /mnt/d/slam/zkyd_mola --build-base /home/bernardx526/zkyd_mola_ws/build/phase-d --install-base /home/bernardx526/zkyd_mola_ws/install/phase-d --log-base /home/bernardx526/zkyd_mola_ws/log/phase-d --packages-select kinematic_simulator
colcon test --base-paths /mnt/d/slam/zkyd_mola --build-base /home/bernardx526/zkyd_mola_ws/build/phase-d --install-base /home/bernardx526/zkyd_mola_ws/install/phase-d --log-base /home/bernardx526/zkyd_mola_ws/log/phase-d --packages-select kinematic_simulator
colcon test-result --test-result-base /home/bernardx526/zkyd_mola_ws/build/phase-d --verbose
cd /mnt/d/slam/zkyd_mola
git add nav/kinematic_simulator
git commit -m "feat: add deterministic navigation simulator"
```

---

### Task 2：实现测试专用真值定位插件与 navigation 模式 bringup

**Files:**

- Create: `system_tests/ground_truth_localization/CMakeLists.txt`
- Create: `system_tests/ground_truth_localization/package.xml`
- Create: `system_tests/ground_truth_localization/plugins.xml`
- Create: `system_tests/ground_truth_localization/plugin_description.yaml`
- Create: `system_tests/ground_truth_localization/src/ground_truth_localization.cpp`
- Create: `system_tests/ground_truth_localization/test/test_ground_truth_localization.cpp`
- Create: `system_bringup/launch/navigation_sim.launch.py`
- Create: `system_bringup/config/navigation_sim.yaml`

- [ ] **Step 1: 写定位插件契约测试**

插件只在 `BUILD_TESTING` 下构建。输入 simulator 真值，发布 identity `map→odom` 和 Healthy 状态；冻结/超时故障注入后 health 在 200ms 内转 Error；reset 恢复。生产 `mapping.yaml` 与 `localization.yaml` 中禁止出现该 class id。

- [ ] **Step 2: 实现与装配**

navigation mode 同时启动 simulator、map_server、GroundTruthLocalizationPlugin、navigation_supervisor 和 Nav2，不启动 mapping Engine。launch 参数 `nav_config` 只能取 `a` 或 `b`；其他值启动失败。

- [ ] **Step 3: 测试并提交**

```bash
colcon build --base-paths /mnt/d/slam/zkyd_mola --build-base /home/bernardx526/zkyd_mola_ws/build/phase-d --install-base /home/bernardx526/zkyd_mola_ws/install/phase-d --log-base /home/bernardx526/zkyd_mola_ws/log/phase-d --packages-up-to ground_truth_localization
source /home/bernardx526/zkyd_mola_ws/install/phase-d/setup.bash
colcon test --base-paths /mnt/d/slam/zkyd_mola --build-base /home/bernardx526/zkyd_mola_ws/build/phase-d --install-base /home/bernardx526/zkyd_mola_ws/install/phase-d --log-base /home/bernardx526/zkyd_mola_ws/log/phase-d --packages-select ground_truth_localization system_bringup
git add system_tests/ground_truth_localization system_bringup
git commit -m "test: add deterministic localization for navigation"
```

---

### Task 3：建立两套 Nav2 原生插件配置

**Files:**

- Create: `nav/nav_bringup/CMakeLists.txt`
- Create: `nav/nav_bringup/package.xml`
- Create: `nav/nav_bringup/launch/nav2.launch.py`
- Create: `nav/nav_bringup/config/nav2_a.yaml`
- Create: `nav/nav_bringup/config/nav2_b.yaml`
- Create: `nav/nav_bringup/config/common_costmaps.yaml`
- Create: `nav/nav_bringup/behavior_trees/navigate_to_pose.xml`
- Create: `nav/nav_bringup/test/test_plugin_configs.py`
- Create: `docs/navigation-configs.md`

- [ ] **Step 1: 写配置静态测试**

组合 A 必须加载 `nav2_navfn_planner/NavfnPlanner` 和 `nav2_regulated_pure_pursuit_controller/RegulatedPurePursuitController`。组合 B 必须加载 `nav2_smac_planner/SmacPlanner2D` 和 `nav2_mppi_controller::MPPIController`。两者共享 StaticLayer、ObstacleLayer、InflationLayer、footprint、速度边界和 behavior tree。

测试 class id 可由当前 Nav2 安装发现；错误 class fixture 必须使 lifecycle manager 不激活 planner/controller server。

- [ ] **Step 2: 写最小初始参数**

全局 costmap 0.05m resolution；局部 costmap 6m×6m rolling window；robot footprint 使用 0.70m×0.50m 矩形；inflation radius 0.45m；transform tolerance 0.2s。所有参数与 simulator 限幅一致。

- [ ] **Step 3: 启动 smoke、调整并提交**

```bash
source /opt/ros/humble/setup.bash
source /home/bernardx526/zkyd_mola_ws/install/phase-d/setup.bash
timeout 30s ros2 launch nav_bringup nav2.launch.py nav_config:=a autostart:=true
timeout 30s ros2 launch nav_bringup nav2.launch.py nav_config:=b autostart:=true
```

Expected: 两组 server 进入 Active，无 plugin load error；timeout 退出只用于 smoke，正式测试由 launch_testing 正常关闭。

```bash
git add nav/nav_bringup docs/navigation-configs.md
git commit -m "feat: configure two modular nav2 stacks"
```

---

### Task 4：实现 Navigation Supervisor 和安全停止

**Files:**

- Create: `nav/navigation_supervisor/CMakeLists.txt`
- Create: `nav/navigation_supervisor/package.xml`
- Create: `nav/navigation_supervisor/include/zkyd_mola/navigation_supervisor/navigation_supervisor.hpp`
- Create: `nav/navigation_supervisor/src/navigation_supervisor.cpp`
- Create: `nav/navigation_supervisor/src/main.cpp`
- Create: `nav/navigation_supervisor/test/test_goal_gating.py`
- Create: `nav/navigation_supervisor/test/test_health_stop.py`
- Create: `nav/navigation_supervisor/test/test_cancel_stop.py`
- Create: `nav/navigation_supervisor/config/supervisor.yaml`

- [ ] **Step 1: 写门控和停车失败测试**

只有 map 已加载、`map→odom→base_link` 连通且 localization health Healthy 才把 `NavigateToPose` 转发给 Nav2。健康转 false 或 TF 超时后取消当前 goal，并连续发布零 `cmd_vel` 500ms。用户 cancel 同样在 500ms 内归零。用消息时间戳测停止延迟，不用 sleep 猜测。

- [ ] **Step 2: 实现 supervisor**

对外 action 为 `/navigate_to_pose`，内部 Nav2 action remap 为 `/nav2/navigate_to_pose`；速度链为 Nav2 `/nav2/cmd_vel` → supervisor `/cmd_vel`。supervisor 保存 goal state、重规划计数、last nonzero command、cancel reason；不可达、被取消、定位丢失映射为不同 result code。

- [ ] **Step 3: 测试并提交**

```bash
colcon build --base-paths /mnt/d/slam/zkyd_mola --build-base /home/bernardx526/zkyd_mola_ws/build/phase-d --install-base /home/bernardx526/zkyd_mola_ws/install/phase-d --log-base /home/bernardx526/zkyd_mola_ws/log/phase-d --packages-up-to navigation_supervisor
source /home/bernardx526/zkyd_mola_ws/install/phase-d/setup.bash
colcon test --base-paths /mnt/d/slam/zkyd_mola --build-base /home/bernardx526/zkyd_mola_ws/build/phase-d --install-base /home/bernardx526/zkyd_mola_ws/install/phase-d --log-base /home/bernardx526/zkyd_mola_ws/log/phase-d --packages-select navigation_supervisor
colcon test-result --test-result-base /home/bernardx526/zkyd_mola_ws/build/phase-d --verbose
git add nav/navigation_supervisor
git commit -m "feat: gate navigation and enforce safe stop"
```

---

### Task 5：实现两套导航系统验收

**Files:**

- Create: `system_tests/navigation_validation/CMakeLists.txt`
- Create: `system_tests/navigation_validation/package.xml`
- Create: `system_tests/navigation_validation/launch/navigation_validation.launch.py`
- Create: `system_tests/navigation_validation/navigation_validation/runner.py`
- Create: `system_tests/navigation_validation/navigation_validation/metrics.py`
- Create: `system_tests/navigation_validation/test/test_metric_rules.py`
- Create: `scripts/run_navigation_validation.sh`
- Create: `docs/validation/phase-d-report.md`

- [ ] **Step 1: 写 metrics 规则单测**

通过条件固定为：最终位置误差 <0.25m；路径不穿占据栅格；无 collision；cancel 和 health-loss 后 500ms 内归零；不可达目标明确失败；错误插件不进入 Active。报告包含 config、path length、duration、replans、minimum obstacle distance、final error、stop latency、collision count。

- [ ] **Step 2: 实现场景**

每个配置执行四个隔离场景：可达 S 形路线、用户 cancel、定位 health loss、封闭区域不可达。每个场景 reset simulator、clear costmaps、固定 seed 526；单场景超时 180 秒，总预算 20 分钟。

- [ ] **Step 3: 运行组合 A 和 B**

```bash
source /opt/ros/humble/setup.bash
source /home/bernardx526/zkyd_mola_ws/install/phase-d/setup.bash
bash /mnt/d/slam/zkyd_mola/scripts/run_navigation_validation.sh --config a
bash /mnt/d/slam/zkyd_mola/scripts/run_navigation_validation.sh --config b
```

Expected:

```text
/home/bernardx526/zkyd_mola_ws/artifacts/navigation-a/report.json
/home/bernardx526/zkyd_mola_ws/artifacts/navigation-b/report.json
```

两个报告 `passed` 都为 true。

- [ ] **Step 4: fresh 重跑并提交**

```bash
bash /mnt/d/slam/zkyd_mola/scripts/run_navigation_validation.sh --all --fresh
python3 -m json.tool /home/bernardx526/zkyd_mola_ws/artifacts/navigation-a/report.json
python3 -m json.tool /home/bernardx526/zkyd_mola_ws/artifacts/navigation-b/report.json
```

`phase-d-report.md` 记录两组所有实际 metrics、Nav2 版本、插件 class ids 和失败注入结果。

```bash
cd /mnt/d/slam/zkyd_mola
git add system_tests/navigation_validation scripts/run_navigation_validation.sh docs/validation/phase-d-report.md nav/nav_bringup/config
git commit -m "test: validate both nav2 plugin combinations"
```

## Phase D 完成门槛

- 两套 Nav2 配置都能从 YAML 选择并正常 Active。
- 两套配置都完成可达、cancel、health-loss、不可达四场景。
- final error、碰撞、路径占用、500ms 停止规则全部通过。
- simulator 的结果在相同 seed 下逐次一致。
- GroundTruthLocalizationPlugin 只存在测试构建，生产配置无法引用它。
