# Phase E：完整系统验收、文档与交付实施计划

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task.

**Goal:** 用全新 WSL workspace 对 Phase A–D 做一次统一、可追溯的验收，补齐 mapping/localization/navigation/validation 四种运行入口和从零文档，并生成最终系统分析报告。

**Architecture:** `scripts/validate_all.sh` 是唯一总入口，按依赖顺序执行环境审计、core 矩阵、colcon/plugin 测试、MID360 bag、Nav2 A/B 和故障注入。每个子验收写独立 JSON，总报告只汇总原始 JSON，不根据日志关键字臆测成功。源码、外部依赖和数据输入都记录 hash/SHA。

**Tech Stack:** Bash、CMake/CTest、colcon/launch_testing、ROS 2 Humble、Python 3 JSON 报告、ros2 doctor、Git。

**Depends on:** Phase A、B、C、D 各自报告为通过状态。

---

### Task 1：补齐四种互斥运行模式和统一 bringup

**Files:**

- Create: `system_bringup/launch/localization.launch.py`
- Create: `system_bringup/launch/navigation.launch.py`
- Create: `system_bringup/launch/validation.launch.py`
- Create: `system_bringup/config/slam_localization.yaml`
- Create: `system_bringup/config/navigation.yaml`
- Create: `system_bringup/test/test_mode_exclusivity.py`
- Create: `docs/run-localization.md`
- Create: `docs/run-navigation.md`

- [ ] **Step 1: 写模式互斥测试**

mapping 允许写地图，不启动 Nav2；localization 必须加载已有地图，不写地图；navigation 必须满足 localization health 后才激活 Nav2；validation 非交互且以退出码表示结果。传入两个模式或 mapping 与 Nav2 同启必须在 launch 解析阶段失败。

- [ ] **Step 2: 实现入口**

`mapping.launch.py`、`localization.launch.py`、`navigation.launch.py` 都复用内部 include，但各自只暴露本模式需要的参数。`validation.launch.py` 接受 `suite=bag` 或 `suite=navigation`，其他值失败。所有 launch 都支持 `use_sim_time`、`output_dir`、`autostart`。

- [ ] **Step 3: 测试并提交**

```bash
source /opt/ros/humble/setup.bash
source /home/bernardx526/zkyd_mola_ws/install/phase-d/setup.bash
colcon test --base-paths /mnt/d/slam/zkyd_mola --build-base /home/bernardx526/zkyd_mola_ws/build/phase-d --install-base /home/bernardx526/zkyd_mola_ws/install/phase-d --log-base /home/bernardx526/zkyd_mola_ws/log/phase-d --packages-select system_bringup
colcon test-result --test-result-base /home/bernardx526/zkyd_mola_ws/build/phase-d --verbose
cd /mnt/d/slam/zkyd_mola
git add system_bringup docs/run-localization.md docs/run-navigation.md
git commit -m "feat: expose mutually exclusive system modes"
```

---

### Task 2：建立环境审计和总验收脚本

**Files:**

- Create: `scripts/validate_environment.sh`
- Create: `scripts/validate_all.sh`
- Create: `scripts/lib/validation_common.sh`
- Create: `system_tests/reporting/report_schema.json`
- Create: `system_tests/reporting/merge_reports.py`
- Create: `system_tests/reporting/test_merge_reports.py`
- Create: `docs/validation/README.md`

- [ ] **Step 1: 写报告合并失败测试**

缺子报告、schema 版本不一致、`passed=false`、输入 SHA 不一致、时间倒退、重复 suite id 都使总报告失败。成功报告包含 environment、git、dependencies、core、plugins、bag、navigation_a、navigation_b、faults、artifacts 和 limitations。

- [ ] **Step 2: 实现环境审计**

检查 Ubuntu 22.04、ROS Humble、Nav2 1.1.20、Open3D 0.14.1、GTSAM 4.2.0、bag 大小/topic、Git dirty state、磁盘剩余空间 ≥15GiB；打印并记录所有版本。`AMENT_PREFIX_PATH`、`CMAKE_PREFIX_PATH` 和 compile commands 中出现本机 X30/M20 路径时立即失败。

- [ ] **Step 3: 实现总入口**

`validate_all.sh` 使用 `set -euo pipefail`，支持 `--skip-bag` 仅供快速开发；正式报告拒绝 skip 标志。每个 suite 有明确超时、日志路径、退出码和 JSON。中途失败保留已有 artifacts，但总报告 `passed=false`。

- [ ] **Step 4: 单测并提交**

```bash
python3 -m pytest /mnt/d/slam/zkyd_mola/system_tests/reporting/test_merge_reports.py -q
bash /mnt/d/slam/zkyd_mola/scripts/validate_environment.sh
cd /mnt/d/slam/zkyd_mola
git add scripts system_tests/reporting docs/validation/README.md
git commit -m "test: add auditable system validation entrypoint"
```

---

### Task 3：执行 fresh core、告警、UBSan 和依赖隔离矩阵

**Files:**

- Modify: `scripts/validate_all.sh`
- Create: `docs/validation/core-final.json`

- [ ] **Step 1: 清理并执行三个独立 build 目录**

```bash
bash /mnt/d/slam/zkyd_mola/scripts/validate_environment.sh
cmake -S /mnt/d/slam/zkyd_mola -B /home/bernardx526/zkyd_mola_ws/build/final-core-release -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_FLAGS="-Wall -Wextra -Wpedantic -Werror"
cmake --build /home/bernardx526/zkyd_mola_ws/build/final-core-release -j2
ctest --test-dir /home/bernardx526/zkyd_mola_ws/build/final-core-release --output-on-failure
cmake -S /mnt/d/slam/zkyd_mola -B /home/bernardx526/zkyd_mola_ws/build/final-core-ubsan -DCMAKE_BUILD_TYPE=Debug -DCMAKE_CXX_FLAGS="-fsanitize=undefined -fno-omit-frame-pointer" -DCMAKE_EXE_LINKER_FLAGS="-fsanitize=undefined"
cmake --build /home/bernardx526/zkyd_mola_ws/build/final-core-ubsan -j2
UBSAN_OPTIONS=halt_on_error=1:print_stacktrace=1 ctest --test-dir /home/bernardx526/zkyd_mola_ws/build/final-core-ubsan --output-on-failure
bash /mnt/d/slam/zkyd_mola/scripts/ci/test_dependency_isolation.sh
```

- [ ] **Step 2: 生成 core JSON**

记录三组 configure/build/test 退出码、测试总数、时长、compiler、flags 和 dependency-isolation 三种组合。JSON 由脚本生成，不手写通过状态。

- [ ] **Step 3: 提交脚本变化，不提交机器 artifacts**

```bash
cd /mnt/d/slam/zkyd_mola
git add scripts/validate_all.sh
git commit -m "test: include core verification matrix"
```

`docs/validation/core-final.json` 只在最终报告生成时从机器 artifact 脱敏复制；不得包含绝对用户名之外的密钥或环境变量值。

---

### Task 4：执行 fresh colcon 与插件错误矩阵

**Files:**

- Modify: `scripts/validate_all.sh`
- Create: `system_tests/plugin_loader/test_process_restart.py`
- Create: `docs/validation/plugins-final.json`

- [ ] **Step 1: 从新目录构建全部 ROS 包**

```bash
source /opt/ros/humble/setup.bash
colcon build --base-paths /home/bernardx526/zkyd_mola_ws/src --build-base /home/bernardx526/zkyd_mola_ws/build/final-ros --install-base /home/bernardx526/zkyd_mola_ws/install/final-ros --log-base /home/bernardx526/zkyd_mola_ws/log/final-ros --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_FLAGS="-Wall -Wextra -Wpedantic"
source /home/bernardx526/zkyd_mola_ws/install/final-ros/setup.bash
colcon test --base-paths /home/bernardx526/zkyd_mola_ws/src --build-base /home/bernardx526/zkyd_mola_ws/build/final-ros --install-base /home/bernardx526/zkyd_mola_ws/install/final-ros --log-base /home/bernardx526/zkyd_mola_ws/log/final-ros
colcon test-result --test-result-base /home/bernardx526/zkyd_mola_ws/build/final-ros --verbose
```

- [ ] **Step 2: 验证真实进程重启切换**

测试分别以 stack A 和 B 启动独立 `slam_node` 进程，检查实际 class id 后正常关闭；同一进程中请求改变 type 必须被拒绝。随后逐一运行不存在 class、API mismatch、错误 base、坏 manifest、非法参数，全部保持 inactive 并以非零 validation 退出。

- [ ] **Step 3: 生成 plugin JSON 并提交测试**

```bash
python3 /mnt/d/slam/zkyd_mola/system_tests/plugin_loader/test_process_restart.py
cd /mnt/d/slam/zkyd_mola
git add system_tests/plugin_loader/test_process_restart.py scripts/validate_all.sh
git commit -m "test: validate plugins across real process restarts"
```

---

### Task 5：重跑真实 bag、两套导航与故障注入

**Files:**

- Modify: `scripts/validate_all.sh`
- Create: `system_tests/fault_validation/fault_matrix.yaml`
- Create: `system_tests/fault_validation/run_fault_matrix.py`
- Create: `system_tests/fault_validation/test_fault_rules.py`
- Create: `docs/validation/faults-final.json`

- [ ] **Step 1: 定义故障矩阵**

固定覆盖 source 无消息、LoopDetector 抛异常、Registration 超时、Backend 抛异常、GlobalMap 失败、TF 中断、localization health false、Nav2 plugin load error、用户 cancel、不可达 goal。每项声明 expected engine/node state、diagnostic code、goal result 和速度归零上限。

- [ ] **Step 2: 写规则测试并实现 runner**

runner 逐项启动全新进程，避免不可恢复线程污染下一个场景。Backend 失败必须 Error；detector/registration 失败允许 odometry-only Degraded；map 失败保留轨迹；导航类故障 500ms 内零速。

- [ ] **Step 3: 执行三个耗时 suite**

```bash
source /opt/ros/humble/setup.bash
source /home/bernardx526/zkyd_mola_ws/install/final-ros/setup.bash
bash /mnt/d/slam/zkyd_mola/scripts/run_mid360_bag_validation.sh --fresh
bash /mnt/d/slam/zkyd_mola/scripts/run_navigation_validation.sh --all --fresh
python3 /mnt/d/slam/zkyd_mola/system_tests/fault_validation/run_fault_matrix.py
```

Expected: bag、navigation-a、navigation-b、faults 四份 JSON 均 `passed=true`。

- [ ] **Step 4: 提交故障测试**

```bash
cd /mnt/d/slam/zkyd_mola
git add system_tests/fault_validation scripts/validate_all.sh
git commit -m "test: add full system fault matrix"
```

---

### Task 6：生成最终报告并复核文档可重现性

**Files:**

- Modify: `README.md`
- Modify: `docs/core-api.md`
- Modify: `docs/plugin-authoring.md`
- Modify: `docs/dependencies.md`
- Modify: `docs/run-mapping.md`
- Modify: `docs/run-localization.md`
- Modify: `docs/run-navigation.md`
- Create: `docs/architecture.md`
- Create: `docs/troubleshooting.md`
- Create: `docs/validation/final-system-report.md`
- Create: `docs/validation/final-report.json`

- [ ] **Step 1: 从零文档走查**

在新 shell 中只按 README 执行：workspace setup、rosdep、colcon build、core test、synthetic smoke、bag validation、navigation validation。文档不得要求 source 本机 X30/M20 workspace，不使用未声明环境变量，不含占位路径。

- [ ] **Step 2: 运行唯一正式总入口**

```bash
source /opt/ros/humble/setup.bash
bash /mnt/d/slam/zkyd_mola/scripts/validate_all.sh --fresh
```

Expected:

```text
/home/bernardx526/zkyd_mola_ws/artifacts/final/final-report.json
/home/bernardx526/zkyd_mola_ws/artifacts/final/final-system-report.md
```

两份报告都明确显示 PASS，且列出所有子报告路径和 SHA256。

- [ ] **Step 3: 复制脱敏报告到仓库**

只复制测试摘要、版本、指标、相对 artifact 名和 hash；日志中的用户名可保留 `bernardx526`，但删除 IP、设备序列号、环境变量内容和主机 token。报告必须明确限制：未接 X30/M20 真机控制、未做标定/安全认证/耐久测试、插件切换需要重启。

- [ ] **Step 4: 最终一致性检查**

```bash
cd /mnt/d/slam/zkyd_mola
rg -n "TODO|TBD|待定|占位" README.md docs config system_bringup nav slam_ros slam_plugins --glob '!superpowers/plans/**'
rg -n "D:\\\\slam\\\\自研|/mnt/d/slam/自研|X30.*workspace|M20.*workspace" CMakeLists.txt slam_core_api slam_engine slam_plugins slam_ros nav system_bringup config
git diff --check
git status --short
```

Expected: 第一条无未完成项；第二条只允许文档的“禁止复用”说明，不允许构建/launch/config 引用；`git diff --check` 无输出。

- [ ] **Step 5: 提交最终交付**

```bash
git add README.md docs
git commit -m "docs: deliver complete modular slam navigation system"
```

## Phase E 完成门槛

只有以下全部成立才可标记完成：

- fresh core Release、严格告警、UBSan 和依赖隔离通过；
- fresh colcon build/test 通过；
- 配置 + 进程重启能切换 SLAM/Nav2 插件；
- MID360 bag 的 FAST-LIO2/Open3D/GTSAM/地图/TF 验收通过；
- Nav2 A/B 的可达、cancel、health-loss、不可达验收通过；
- 故障矩阵符合设计中的降级/Error/停车行为；
- mapping、localization、navigation、validation 模式互斥且文档可从零复现；
- `final-report.json.passed` 为 true，最终分析报告同时记录能力、证据和探索方案限制。
