# zkyd_mola Phase 0-1 实现计划（MOLA 解剖 + slam_core 骨架）

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 解剖 MOLA 源码提取设计精华（产出架构笔记），并自研出无 ROS 依赖的 `slam_core` 核心库骨架（datatypes / 模块接口 / 引擎 / GTSAM 后端 / ScanContext 回环），通过合成数据测试验证闭环 SLAM 流程正确性。

**Architecture:** 核心层 `slam_core` 为纯 C++17 静态库（零 ROS 依赖），模块间通过回调式接口松耦合，引擎按 YAML 配置装配模块并按时间戳调度；GTSAM 因子图做后端（里程计因子 + 回环因子 + 首帧先验），ScanContext 做回环粗检索（身份相对位姿，ICP 精配准留到 Phase 2）。ROS 2 桥接（Phase 2 计划）只做边缘传输。

**Tech Stack:** C++17、CMake ≥3.16、Eigen3、yaml-cpp、GTSAM（apt 安装）、GoogleTest（FetchContent）、WSL2 + Ubuntu 22.04 + ROS 2 Humble（仅 Phase 0 构建 MOLA 用）。

## Global Constraints

- 代码编辑在 Windows 侧 `D:\slam\zkyd_mola`，**所有构建/测试/git 命令在 WSL 内执行**：`cd /mnt/d/slam/zkyd_mola`
- 构建命令模板：`cmake -S . -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build -j$(nproc) && ctest --test-dir build --output-on-failure`
- 测试命令模板：`ctest --test-dir build -R <TestFilter> --output-on-failure`
- **slam_core 禁止 include 任何 ROS 头文件，禁止依赖 PCL**（点云用自研轻量类型；Open3D 在 Phase 2 引入并做类型转换）
- 依赖仅限：Eigen3、yaml-cpp、GTSAM（`sudo apt install -y libeigen3-dev libyaml-cpp-dev libgtsam-dev`）；GTest 经 FetchContent 拉取 v1.14.0
- C++17；所有自定义类型位于 `namespace zkyd`；头文件路径 `slam_core/<name>.hpp`
- 模块即插即用：新算法模块必须只通过 `engine:` YAML 段一行切换，不允许改引擎代码
- TDD 节奏：先写失败测试 → 运行确认失败 → 最小实现 → 运行确认通过 → 提交
- git 提交在 WSL 执行；Task 5 会设置仓库级 user.name/email（zkyd / zkyd@local）
- 提交信息风格：`test:`（仅测试）、`feat:`（功能+测试）、`docs:`（文档）

---

# Phase 0 —— MOLA 解剖（研究任务，产出架构笔记）

### Task 1: MOLA 源码克隆与构建

**Files:**
- Create: `docs/phase0-notes-draft.md`（草稿，Task 4 汇总为正式笔记）

**Interfaces:**
- Produces: `~/mola` 可构建源码树；构建命令与依赖清单（供 Task 2/3 使用）

- [ ] **Step 1: 克隆 MOLA 源码**

```bash
git clone --depth 1 https://github.com/MOLAorg/mola.git ~/mola
ls ~/mola
```

Expected: 列出 `config/ mola_cli/ mola_lib/ mola_msgs/ mola_gtsam_backend/ mola_lidar_odometry/` 等目录。

- [ ] **Step 2: 阅读 README 的构建依赖说明，安装系统依赖**

```bash
cd ~/mola
grep -n -A 30 -i "dependencies\|install" README.md | head -80
```

按 README 所列安装。预期清单（以 README 实际内容为准，缺包报错时再补）：
```bash
sudo apt-get update
sudo apt-get install -y libgtsam-dev libyaml-cpp-dev libmrpt-dev
sudo apt-get install -y ros-humble-angles ros-humble-cv-bridge ros-humble-geometry-msgs \
  ros-humble-nav-msgs ros-humble-pcl-ros ros-humble-rclcpp ros-humble-rclpy \
  ros-humble-rosbag2 ros-humble-rviz2 ros-humble-sensor-msgs ros-humble-std-msgs \
  ros-humble-std-srvs ros-humble-tf2 ros-humble-tf2-eigen ros-humble-tf2-geometry-msgs \
  ros-humble-tf2-ros ros-humble-visualization-msgs
```

Expected: 安装成功无报错。

- [ ] **Step 3: colcon 构建**

```bash
source /opt/ros/humble/setup.bash
cd ~/mola
colcon build --event-handlers console_cohesion+ 2>&1 | tee build.log
grep -c "^Failed" build.log || true
```

Expected: `grep -c "^Failed"` 输出 0。
若 `mola_viz`（依赖 pangolin）等非必需包失败：改用 `colcon build --packages-up-to mola-cli --packages-skip mola_viz --event-handlers console_cohesion+`，保证 `mola-cli` 可用即可。

- [ ] **Step 4: 记录并提交草稿**

把以下内容写入 `docs/phase0-notes-draft.md` 并提交：
```markdown
# Phase 0 笔记草稿（Task 1 构建）
- 依赖清单（apt 包名，含版本）
- 构建命令与耗时
- 构建踩坑记录（哪些包失败/跳过、原因）
```

```bash
cd /mnt/d/slam/zkyd_mola
git add docs/phase0-notes-draft.md
git commit -m "docs: phase0 构建记录草稿"
```

---

### Task 2: 跑通 MOLA demo（优先自己的 rosbag，失败则用 KITTI）

**Files:**
- Modify: `docs/phase0-notes-draft.md`

**Interfaces:**
- Consumes: Task 1 构建好的 `~/mola`（含 `mola-cli`、`mola_input_rosbag2`、`mola_input_kitti_dataset`）
- Produces: MOLA 实机运行观察记录（模块启动日志、输出话题/文件、资源占用）

- [ ] **Step 1: 尝试方案 A —— 用自己的 rosbag 跑 mola_input_rosbag2**

```bash
mkdir -p ~/bags
cp -r /mnt/d/slam/data/bag_ros2 ~/bags/   # 若目录过大，先复制其中一个小 bag 文件
ls ~/mola/config | grep -i -E "rosbag|bag"
grep -n -E "topic|file|path|bag" ~/mola/config/<找到的rosbag配置>.yaml | head -40
```

编辑该 yaml：把 bag 路径改为 `~/bags/...`，点云话题改为 bag 内实际话题（先 `ros2 bag info <bag路径>` 查看话题名，预期有 `/livox/points` 或类似 PointCloud2 话题）。然后运行：

```bash
source /opt/ros/humble/setup.bash
source ~/mola/install/setup.bash
cd ~/mola
mola-cli --cfg config/<rosbag配置>.yaml
```

Expected: 终端输出各模块加载/启动日志，点云与位姿持续输出；Ctrl-C 停止无崩溃。
若方案 A 失败（话题不兼容等），记下失败原因到草稿，继续 Step 2。

- [ ] **Step 2: 方案 B —— 下载 KITTI odometry seq 00 跑 kitti demo**

```bash
mkdir -p ~/kitti && cd ~/kitti
wget https://s3.eu-central-1.amazonaws.com/avg-kitti/data_odometry_velodyne/00.zip
unzip -q 00.zip     # 解出 dataset/sequences/00（约 4.5GB，视网络调整）
ls ~/mola/config | grep -i kitti
grep -n -E "dataset|path|dir|seq" ~/mola/config/<kitti配置>.yaml | head -20
```

按文件实际字段名修改数据路径为 `~/kitti/dataset/sequences/00`，运行：

```bash
source /opt/ros/humble/setup.bash
source ~/mola/install/setup.bash
cd ~/mola
mola-cli --cfg config/<kitti配置>.yaml
```

Expected: 运行完成（或 Ctrl-C）无崩溃，输出全局地图/轨迹（观察终端日志与输出文件）。

- [ ] **Step 3: 记录观察并提交**

在 `docs/phase0-notes-draft.md` 追加：运行的配置文件名与关键参数、启动日志片段（模块名列表）、输出物（话题/文件）、资源占用（CPU/内存，`top` 观察）、遇到的报错与处理。
```bash
git add docs/phase0-notes-draft.md
git commit -m "docs: phase0 demo 运行记录"
```

---

### Task 3: 精读 MOLA 核心源码（LMR / 模块装配 / 后端 / 消息协议）

**Files:**
- Modify: `docs/phase0-notes-draft.md`

**Interfaces:**
- Consumes: Task 1 的 `~/mola` 源码树
- Produces: 四组源码发现（供 Task 4 汇总）

- [ ] **Step 1: 精读 LMR 数据表示**

```bash
grep -rn "LMR" ~/mola/mola_msgs/msg/ | head -20
grep -rn "struct LMR\|class LMR" ~/mola/mola_lib/ | head -20
```

读 LMR 消息定义与 mola_lib 内对应 C++ 类型，记录：全部字段、坐标系约定、时间戳类型、点云下采样策略（哪个模块做的、体素尺寸参数名）。

- [ ] **Step 2: 精读模块接口与装配机制**

```bash
grep -rn "class Module\|virtual.*Module\|module_factory\|loadModule" ~/mola/mola_lib/ ~/mola/mola_cli/ | head -40
```

读模块基类定义与 mola-cli 的模块加载代码，记录：模块如何声明（工厂/注册宏？）、YAML 配置如何映射到模块实例、模块间如何接线（话题？直连？）、生命周期（start/stop 约定）。

- [ ] **Step 3: 精读 GTSAM 后端因子构建**

```bash
grep -rn "BetweenFactor\|PriorFactor\|noiseModel\|Information" ~/mola/mola_gtsam_backend/ | head -40
```

读因子构建处代码，记录：里程计因子与回环因子的构建方式、信息矩阵如何确定（固定？按配准分数？）、优化触发策略（每 N 帧？回环时？）。

- [ ] **Step 4: 整理模块间消息协议**

```bash
ls ~/mola/mola_msgs/msg/
for f in ~/mola/mola_msgs/msg/*.msg; do echo "=== $f"; grep -E "^\w+ " "$f"; done
```

记录每个消息名与字段（整理成表格写进草稿），标注哪些在 Phase 1 中我们不需要。

- [ ] **Step 5: 提交发现**

```bash
cd /mnt/d/slam/zkyd_mola
git add docs/phase0-notes-draft.md
git commit -m "docs: phase0 源码精读记录"
```

---

### Task 4: 汇总架构笔记（Phase 0 交付物）

**Files:**
- Create: `docs/mola-architecture-notes.md`
- Delete: `docs/phase0-notes-draft.md`

**Interfaces:**
- Consumes: Task 1-3 草稿
- Produces: 正式架构笔记，Phase 1 各任务的设计依据

- [ ] **Step 1: 写正式笔记**

创建 `docs/mola-architecture-notes.md`，结构固定为：

```markdown
# MOLA 架构解剖笔记（zkyd_mola 参考）

## 1. LMR 数据表示
（从 Task 3 Step 1 整理：字段表 + 与 zkyd 版 LMR 的差异）

## 2. 模块接口与装配机制
（从 Task 3 Step 2 整理：工厂/配置/接线方式）

## 3. 后端因子图设计
（从 Task 3 Step 3 整理：因子类型、信息矩阵、优化触发）

## 4. 模块间消息协议清单
（从 Task 3 Step 4 整理成表格）

## 5. 构建与运行经验
（从 Task 1-2 整理：依赖清单、demo 运行参数、踩坑）

## 6. 设计取舍清单（照搬 / 改进 / 不用）
每项一行：结论 | 理由
- 照搬：时间戳驱动、YAML 装配、因子图+信息矩阵
- 改进：模块输出统一回调式（MOLA 用 topic）、核心层零 ROS、LMR 字段精简
- 不用：模块间 ROS topic 通信（进程内直连）、mola_viz（Pangolin 依赖）、MRPT 依赖
```

- [ ] **Step 2: 删除草稿并提交**

```bash
git rm docs/phase0-notes-draft.md
git add docs/mola-architecture-notes.md
git commit -m "docs: MOLA 架构解剖笔记定稿"
```

---

# Phase 1 —— slam_core 核心库骨架

### Task 5: 项目脚手架 + 工具链验证

**Files:**
- Create: `CMakeLists.txt`
- Create: `slam_core/CMakeLists.txt`
- Create: `slam_core/include/slam_core/version.hpp`
- Create: `slam_core/src/version.cpp`
- Create: `slam_tests/CMakeLists.txt`
- Create: `slam_tests/test_smoke.cpp`
- Create: `.gitignore`

**Interfaces:**
- Produces: 可配置的 CMake 工程；`zkyd::version()` 返回 `"0.1.0"`；`slam_core` 静态库目标；`slam_core_tests` 测试可执行（GTest 集成）

- [ ] **Step 1: 写失败测试（冒烟测试验证工具链）**

创建 `slam_tests/test_smoke.cpp`：
```cpp
#include <gtest/gtest.h>
#include <Eigen/Dense>
#include "slam_core/version.hpp"

TEST(Smoke, EigenAvailable) {
  Eigen::Matrix3d m = Eigen::Matrix3d::Identity();
  EXPECT_TRUE(m.isIdentity());
}

TEST(Smoke, VersionString) {
  EXPECT_EQ(zkyd::version(), "0.1.0");
}
```

- [ ] **Step 2: 写构建脚本，运行确认失败**

创建 `.gitignore`：
```
build/
*.log
```

创建根 `CMakeLists.txt`：
```cmake
cmake_minimum_required(VERSION 3.16)
project(zkyd_mola LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_subdirectory(slam_core)
add_subdirectory(slam_tests)
```

创建 `slam_core/CMakeLists.txt`：
```cmake
find_package(Eigen3 3.3 REQUIRED NO_MODULE)
find_package(yaml-cpp REQUIRED)
find_package(GTSAM REQUIRED)

add_library(slam_core STATIC
  src/version.cpp
)
target_include_directories(slam_core PUBLIC include)
target_link_libraries(slam_core PUBLIC Eigen3::Eigen yaml-cpp GTSAM::gtsam)
```

创建 `slam_tests/CMakeLists.txt`：
```cmake
include(FetchContent)
FetchContent_Declare(googletest
  URL https://github.com/google/googletest/archive/refs/tags/v1.14.0.zip
)
set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
FetchContent_MakeAvailable(googletest)

add_executable(slam_core_tests
  test_smoke.cpp
)
target_link_libraries(slam_core_tests PRIVATE slam_core GTest::gtest_main)
include(GoogleTest)
gtest_discover_tests(slam_core_tests)
```

运行（预期 FAIL：`slam_core/version.hpp` 不存在）：
```bash
cd /mnt/d/slam/zkyd_mola
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release 2>&1 | tail -5
cmake --build build -j$(nproc) 2>&1 | tail -5
```
Expected: 编译报错 `fatal error: slam_core/version.hpp: No such file or directory`。

- [ ] **Step 3: 最小实现**

创建 `slam_core/include/slam_core/version.hpp`：
```cpp
#pragma once
#include <string>
namespace zkyd {
std::string version();
}
```

创建 `slam_core/src/version.cpp`：
```cpp
#include "slam_core/version.hpp"
namespace zkyd {
std::string version() { return "0.1.0"; }
}
```

- [ ] **Step 4: 构建 + 测试通过**

```bash
cd /mnt/d/slam/zkyd_mola
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j$(nproc)
ctest --test-dir build --output-on-failure
```
Expected: 2 个测试全部 PASS。

- [ ] **Step 5: 设置 git 配置并提交**

```bash
git config user.name "zkyd"
git config user.email "zkyd@local"
git add .gitignore CMakeLists.txt slam_core slam_tests
git commit -m "feat: 脚手架与工具链冒烟测试（CMake+Eigen+GTest）"
```

---

### Task 6: datatypes —— 核心数据结构

**Files:**
- Create: `slam_core/include/slam_core/datatypes.hpp`
- Create: `slam_core/src/datatypes.cpp`
- Create: `slam_tests/test_datatypes.cpp`
- Modify: `slam_core/CMakeLists.txt`（加 src/datatypes.cpp）
- Modify: `slam_tests/CMakeLists.txt`（加 test_datatypes.cpp）

**Interfaces:**
- Produces（后续所有任务消费）：
  - `struct Pose3D { Eigen::Quaterniond q; Eigen::Vector3d t; double timestamp; std::string frame_id; int source_id; Eigen::Isometry3d toIsometry() const; static Pose3D fromIsometry(const Eigen::Isometry3d&, double ts=0.0); Pose3D composedWith(const Pose3D& rel) const; Pose3D relativeTo(const Pose3D& other) const; }`（`relativeTo` 语义：`this = other ⊕ delta`）
  - `struct PointXYZI { float x,y,z,intensity; }`
  - `struct PointCloud { double timestamp; std::string frame_id; std::vector<PointXYZI> points; PointCloud downsampleVoxel(float leaf) const; }`
  - `struct LMR { Pose3D pose; PointCloud cloud; double map_quality; std::string frame_id; }`
  - `enum class ConstraintType { ODOM=0, LOOP=1, PRIOR=2 };`
  - `struct RelativeConstraint { ConstraintType type; double ts_from, ts_to; Pose3D delta; Eigen::Matrix<double,6,6> info; }`
  - `struct Trajectory { std::vector<Pose3D> poses; Pose3D interpolate(double ts) const; }`（poses 按 timestamp 升序）

- [ ] **Step 1: 写失败测试**

创建 `slam_tests/test_datatypes.cpp`：
```cpp
#include <gtest/gtest.h>
#include "slam_core/datatypes.hpp"

using namespace zkyd;

TEST(Pose3D, DefaultIsIdentity) {
  Pose3D p;
  EXPECT_TRUE(p.toIsometry().isApprox(Eigen::Isometry3d::Identity()));
}

TEST(Pose3D, ComposeAndRelativeRoundtrip) {
  Pose3D a;
  a.t = Eigen::Vector3d(1, 2, 3);
  Pose3D b;
  b.t = Eigen::Vector3d(4, 5, 6);
  b.q = Eigen::Quaterniond(Eigen::AngleAxisd(0.3, Eigen::Vector3d::UnitZ()));
  Pose3D rel = b.relativeTo(a);          // a ⊕ rel == b
  Pose3D check = a.composedWith(rel);
  EXPECT_TRUE(check.toIsometry().isApprox(b.toIsometry(), 1e-9));
}

TEST(PointCloud, VoxelDownsampleReduces) {
  PointCloud c;
  for (int i = 0; i < 1000; ++i) {
    c.points.push_back({float(i % 10), float((i / 10) % 10), 0.f, 0.f});
  }
  auto d = c.downsampleVoxel(1.0f);
  EXPECT_GE(d.points.size(), 1u);
  EXPECT_LE(d.points.size(), 100u);      // 10x10 网格 → 最多 100 个体素
}

TEST(Trajectory, InterpolatesByTimestamp) {
  Trajectory t;
  Pose3D p0;
  p0.timestamp = 0.0;
  t.poses.push_back(p0);
  Pose3D p1;
  p1.timestamp = 10.0;
  p1.t = Eigen::Vector3d(10, 0, 0);
  t.poses.push_back(p1);
  Pose3D m = t.interpolate(5.0);
  EXPECT_NEAR(m.t.x(), 5.0, 1e-9);
  EXPECT_DOUBLE_EQ(m.timestamp, 5.0);
}
```

- [ ] **Step 2: 运行确认失败**

把 `src/datatypes.cpp` 加进 `slam_core/CMakeLists.txt`、`test_datatypes.cpp` 加进 `slam_tests/CMakeLists.txt` 后：
```bash
cd /mnt/d/slam/zkyd_mola
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j$(nproc) 2>&1 | tail -5
```
Expected: `fatal error: slam_core/datatypes.hpp: No such file or directory`。

- [ ] **Step 3: 实现头文件**

创建 `slam_core/include/slam_core/datatypes.hpp`：
```cpp
#pragma once
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <cmath>
#include <cstdint>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace zkyd {

struct Pose3D {
  Eigen::Quaterniond q = Eigen::Quaterniond::Identity();
  Eigen::Vector3d t = Eigen::Vector3d::Zero();
  double timestamp = 0.0;
  std::string frame_id = "map";
  int source_id = -1;

  Eigen::Isometry3d toIsometry() const {
    Eigen::Isometry3d iso = Eigen::Isometry3d::Identity();
    iso.linear() = q.toRotationMatrix();
    iso.translation() = t;
    return iso;
  }
  static Pose3D fromIsometry(const Eigen::Isometry3d& iso, double ts = 0.0) {
    Pose3D p;
    p.q = Eigen::Quaterniond(iso.linear());
    p.t = iso.translation();
    p.timestamp = ts;
    return p;
  }
  // this = other ⊕ rel
  Pose3D composedWith(const Pose3D& rel) const {
    return fromIsometry(toIsometry() * rel.toIsometry(), rel.timestamp);
  }
  // 返回 delta，满足 this = other ⊕ delta
  Pose3D relativeTo(const Pose3D& other) const {
    return fromIsometry(other.toIsometry().inverse() * toIsometry(), timestamp);
  }
};

struct PointXYZI {
  float x = 0.f, y = 0.f, z = 0.f, intensity = 0.f;
};

struct PointCloud {
  double timestamp = 0.0;
  std::string frame_id = "sensor";
  std::vector<PointXYZI> points;
  PointCloud downsampleVoxel(float leaf) const;  // impl in datatypes.cpp
};

struct LMR {
  Pose3D pose;
  PointCloud cloud;
  double map_quality = 1.0;
  std::string frame_id = "map";
};

enum class ConstraintType { ODOM = 0, LOOP = 1, PRIOR = 2 };

struct RelativeConstraint {
  ConstraintType type = ConstraintType::ODOM;
  double ts_from = 0.0;
  double ts_to = 0.0;
  Pose3D delta;  // from → to 的实测相对位姿
  Eigen::Matrix<double, 6, 6> info = Eigen::Matrix<double, 6, 6>::Identity();
};

struct Trajectory {
  std::vector<Pose3D> poses;  // 按 timestamp 升序
  Pose3D interpolate(double ts) const;
};

}  // namespace zkyd
```

- [ ] **Step 4: 实现 .cpp**

创建 `slam_core/src/datatypes.cpp`：
```cpp
#include "slam_core/datatypes.hpp"
#include <algorithm>

namespace zkyd {

PointCloud PointCloud::downsampleVoxel(float leaf) const {
  PointCloud out;
  out.timestamp = timestamp;
  out.frame_id = frame_id;
  if (leaf <= 0.0f || points.empty()) return out;

  struct Key {
    int64_t x, y, z;
    bool operator==(const Key& o) const {
      return x == o.x && y == o.y && z == o.z;
    }
  };
  struct Hash {
    size_t operator()(const Key& k) const {
      return std::hash<int64_t>()(k.x) ^
             (std::hash<int64_t>()(k.y) << 1) ^
             (std::hash<int64_t>()(k.z) << 2);
    }
  };
  std::unordered_map<Key, std::pair<Eigen::Vector3d, double>, Hash> acc;
  auto keyOf = [&](float x, float y, float z) {
    return Key{int64_t(std::floor(x / leaf)),
               int64_t(std::floor(y / leaf)),
               int64_t(std::floor(z / leaf))};
  };
  for (const auto& p : points) {
    auto& [sum, cnt] = acc[keyOf(p.x, p.y, p.z)];
    sum += Eigen::Vector3d(p.x, p.y, p.z);
    cnt += 1.0;
  }
  out.points.reserve(acc.size());
  for (const auto& [key, val] : acc) {
    Eigen::Vector3d mean = val.first / val.second;
    out.points.push_back({float(mean.x()), float(mean.y()), float(mean.z()), 0.f});
  }
  return out;
}

Pose3D Trajectory::interpolate(double ts) const {
  if (poses.empty()) return Pose3D();
  if (ts <= poses.front().timestamp) return poses.front();
  if (ts >= poses.back().timestamp) return poses.back();
  for (size_t i = 0; i + 1 < poses.size(); ++i) {
    if (poses[i].timestamp <= ts && ts <= poses[i + 1].timestamp) {
      double t0 = poses[i].timestamp;
      double t1 = poses[i + 1].timestamp;
      double w = (t1 > t0) ? (ts - t0) / (t1 - t0) : 0.0;
      Pose3D r;
      r.q = poses[i].q.slerp(w, poses[i + 1].q);
      r.t = (1.0 - w) * poses[i].t + w * poses[i + 1].t;
      r.timestamp = ts;
      r.frame_id = poses[i + 1].frame_id;
      return r;
    }
  }
  return poses.back();
}

}  // namespace zkyd
```

- [ ] **Step 5: 构建测试通过**

```bash
cd /mnt/d/slam/zkyd_mola
cmake --build build -j$(nproc)
ctest --test-dir build --output-on-failure
```
Expected: 6 个测试全部 PASS（2 冒烟 + 4 新测试）。

- [ ] **Step 6: 提交**

```bash
git add slam_core slam_tests
git commit -m "feat: datatypes 核心数据结构（Pose3D/PointCloud/LMR/约束/Trajectory）"
```

---

### Task 7: Module 抽象接口

**Files:**
- Create: `slam_core/include/slam_core/module.hpp`
- Create: `slam_tests/test_modules.cpp`
- Modify: `slam_tests/CMakeLists.txt`

**Interfaces:**
- Consumes: datatypes（Task 6）
- Produces（Task 8/10/11 实现与 Task 11 引擎消费）：
  - `struct SensorData { double timestamp; std::optional<PointCloud> cloud; }`（std::optional 来自 `<optional>`）
  - `class Module { virtual ~Module(); virtual void configure(const YAML::Node&) = 0; virtual void start() = 0; virtual void stop() = 0; virtual std::string name() const = 0; }`
  - `class OdometryModule : public Module { void setLmrCallback(std::function<void(const LMR&)>); virtual void feedSensors(const SensorData&) = 0; protected: void emitLmr(const LMR&); }`
  - `class RelocalizationModule : public Module { void setConstraintCallback(std::function<void(const RelativeConstraint&)>); virtual void feedLMR(const LMR&) = 0; virtual void query(const LMR&) = 0; virtual void updateGlobalMap(const PointCloud&) {} protected: void emitConstraint(const RelativeConstraint&); }`
  - `class BackendModule : public Module { void setTrajectoryCallback(std::function<void(const Trajectory&)>); virtual void addConstraint(const RelativeConstraint&) = 0; virtual void optimize() = 0; protected: void emitTrajectory(const Trajectory&); }`
  - `class GlobalMapModule : public Module { virtual void update(const Trajectory&, const std::vector<LMR>&) = 0; }`

- [ ] **Step 1: 写失败测试**

创建 `slam_tests/test_modules.cpp`（测试局部 fake 实现）：
```cpp
#include <gtest/gtest.h>
#include "slam_core/module.hpp"

using namespace zkyd;

namespace {
class FakeOdom : public OdometryModule {
 public:
  void configure(const YAML::Node&) override {}
  void start() override { started_ = true; }
  void stop() override { started_ = false; }
  std::string name() const override { return "fake_odom"; }
  void feedSensors(const SensorData&) override { emitLmr(LMR{}); }
  bool started_ = false;
};

class FakeBackend : public BackendModule {
 public:
  void configure(const YAML::Node&) override {}
  void start() override {}
  void stop() override {}
  std::string name() const override { return "fake_backend"; }
  void addConstraint(const RelativeConstraint& c) override { received_.push_back(c); }
  void optimize() override { optimized_++; }
  std::vector<RelativeConstraint> received_;
  int optimized_ = 0;
};
}  // namespace

TEST(ModuleLifecycle, StartStop) {
  FakeOdom m;
  m.start();
  EXPECT_TRUE(m.started_);
  m.stop();
  EXPECT_FALSE(m.started_);
}

TEST(ModuleCallbacks, OdometryEmitsLmr) {
  FakeOdom m;
  int n = 0;
  m.setLmrCallback([&](const LMR&) { n++; });
  m.feedSensors(SensorData{});
  EXPECT_EQ(n, 1);
}

TEST(ModuleCallbacks, BackendReceivesConstraints) {
  FakeBackend b;
  RelativeConstraint c;
  c.type = ConstraintType::LOOP;
  b.addConstraint(c);
  EXPECT_EQ(b.received_.size(), 1u);
  EXPECT_EQ(b.received_[0].type, ConstraintType::LOOP);
  b.optimize();
  EXPECT_EQ(b.optimized_, 1);
}
```

- [ ] **Step 2: 运行确认失败**

在 `slam_tests/CMakeLists.txt` 中 `test_smoke.cpp` 行下追加 `test_modules.cpp`，然后：
```bash
cd /mnt/d/slam/zkyd_mola
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j$(nproc) 2>&1 | tail -5
```
Expected: `fatal error: slam_core/module.hpp: No such file or directory`。

- [ ] **Step 3: 实现接口**

创建 `slam_core/include/slam_core/module.hpp`：
```cpp
#pragma once
#include "slam_core/datatypes.hpp"
#include <yaml-cpp/yaml.h>
#include <functional>
#include <optional>
#include <string>
#include <vector>

namespace zkyd {

struct SensorData {
  double timestamp = 0.0;
  std::optional<PointCloud> cloud;  // IMU 等后续扩展
};

class Module {
 public:
  virtual ~Module() = default;
  virtual void configure(const YAML::Node& cfg) = 0;
  virtual void start() = 0;
  virtual void stop() = 0;
  virtual std::string name() const = 0;
};

class OdometryModule : public Module {
 public:
  using LmrCallback = std::function<void(const LMR&)>;
  void setLmrCallback(LmrCallback cb) { lmr_cb_ = std::move(cb); }
  virtual void feedSensors(const SensorData&) = 0;

 protected:
  void emitLmr(const LMR& lmr) {
    if (lmr_cb_) lmr_cb_(lmr);
  }

 private:
  LmrCallback lmr_cb_;
};

class RelocalizationModule : public Module {
 public:
  using ConstraintCallback = std::function<void(const RelativeConstraint&)>;
  void setConstraintCallback(ConstraintCallback cb) { cst_cb_ = std::move(cb); }
  virtual void feedLMR(const LMR&) = 0;
  virtual void query(const LMR&) = 0;
  virtual void updateGlobalMap(const PointCloud&) {}

 protected:
  void emitConstraint(const RelativeConstraint& c) {
    if (cst_cb_) cst_cb_(c);
  }

 private:
  ConstraintCallback cst_cb_;
};

class BackendModule : public Module {
 public:
  using TrajectoryCallback = std::function<void(const Trajectory&)>;
  void setTrajectoryCallback(TrajectoryCallback cb) { traj_cb_ = std::move(cb); }
  virtual void addConstraint(const RelativeConstraint&) = 0;
  virtual void optimize() = 0;

 protected:
  void emitTrajectory(const Trajectory& t) {
    if (traj_cb_) traj_cb_(t);
  }

 private:
  TrajectoryCallback traj_cb_;
};

class GlobalMapModule : public Module {
 public:
  virtual void update(const Trajectory&, const std::vector<LMR>&) = 0;
};

}  // namespace zkyd
```

- [ ] **Step 4: 构建测试通过**

```bash
cd /mnt/d/slam/zkyd_mola
cmake --build build -j$(nproc)
ctest --test-dir build --output-on-failure
```
Expected: 9 个测试全部 PASS。

- [ ] **Step 5: 提交**

```bash
git add slam_core/include/slam_core/module.hpp slam_tests/test_modules.cpp slam_tests/CMakeLists.txt
git commit -m "feat: 模块抽象接口（Module 基类 + 四大模块 + 回调式输出）"
```

---

### Task 8: GTSAM 因子图后端

**Files:**
- Create: `slam_core/include/slam_core/gtsam_backend.hpp`
- Create: `slam_core/src/gtsam_backend.cpp`
- Create: `slam_tests/test_gtsam_backend.cpp`
- Modify: `slam_core/CMakeLists.txt`
- Modify: `slam_tests/CMakeLists.txt`

**Interfaces:**
- Consumes: `Module`/`RelativeConstraint`/`Trajectory`（Task 6-7）
- Produces（Task 11 引擎消费）：
  - `class GtsamBackend : public BackendModule`
  - 行为约定：`start()` 清空图与值；`addConstraint` 按键时间戳建 key（key 0 自动加强先验 `PriorFactor(0, identity, 1e6*I6)`）；ODOM/LOOP → `BetweenFactor<Pose3>`；每 `optimize_every_n` 条约束自动优化；`optimize()` 用 Levenberg-Marquardt 优化并通过回调发射排序后的 `Trajectory`（位姿保留原时间戳）；`size_t graphSize() const`、`size_t keyCount() const`

- [ ] **Step 1: 写失败测试**

创建 `slam_tests/test_gtsam_backend.cpp`：
```cpp
#include <gtest/gtest.h>
#include "slam_core/gtsam_backend.hpp"
#include <cmath>

using namespace zkyd;

namespace {
// 真值轨迹：绕 Z 轴旋转的圆（半径 10m，40 步每步 9°），终点回到起点
struct Circle {
  static constexpr int N = 40;
  static constexpr double RADIUS = 10.0;

  static Eigen::Isometry3d truthPose(int i) {
    const double th = 2.0 * M_PI * i / N;
    Eigen::Isometry3d p = Eigen::Isometry3d::Identity();
    p.translation() = Eigen::Vector3d(RADIUS * std::cos(th), RADIUS * std::sin(th), 0.0);
    p.linear() = Eigen::AngleAxisd(th, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    return p;
  }
  static Eigen::Isometry3d stepDelta(int i) {  // i → i+1 真值相对
    return truthPose(i).inverse() * truthPose(i + 1);
  }
};
}  // namespace

TEST(GtsamBackend, LoopClosureCorrectsDrift) {
  GtsamBackend backend;
  YAML::Node cfg;
  cfg["optimize_every_n"] = 100000;  // 关闭自动优化，手动触发
  backend.configure(cfg);
  backend.start();

  Trajectory optimized;
  backend.setTrajectoryCallback([&](const Trajectory& t) { optimized = t; });

  Eigen::Isometry3d drifted = Eigen::Isometry3d::Identity();
  const double bias = 0.008727;  // 每步 0.5° 额外旋转 → 40 步累计 20° 漂移
  for (int i = 0; i < Circle::N; ++i) {
    Eigen::Isometry3d trueDelta = Circle::stepDelta(i);
    Eigen::Isometry3d noisyDelta = Eigen::Isometry3d(trueDelta);
    noisyDelta.linear() = Eigen::AngleAxisd(bias, Eigen::Vector3d::UnitZ()).toRotationMatrix() *
                          trueDelta.linear();
    drifted = drifted * noisyDelta;

    RelativeConstraint c;
    c.type = ConstraintType::ODOM;
    c.ts_from = double(i);
    c.ts_to = double(i + 1);
    c.delta = Pose3D::fromIsometry(noisyDelta, double(i + 1));
    c.info = Eigen::Matrix<double, 6, 6>::Identity();
    backend.addConstraint(c);
  }

  // 回环：帧 0 ↔ 帧 40，身份相对位姿（真值终点即起点）
  RelativeConstraint loop;
  loop.type = ConstraintType::LOOP;
  loop.ts_from = 0.0;
  loop.ts_to = double(Circle::N);
  loop.delta = Pose3D{};
  loop.info = Eigen::Matrix<double, 6, 6>::Identity() * 100.0;
  backend.addConstraint(loop);

  // 优化前：末帧（帧 40）漂移量应 > 1m（20° × 10m ≈ 3.4m 位置误差）
  Eigen::Isometry3d endDrift = drifted.inverse() * Circle::truthPose(Circle::N);
  EXPECT_GT(endDrift.translation().norm(), 1.0);

  backend.optimize();

  ASSERT_FALSE(optimized.poses.empty());
  EXPECT_EQ(optimized.poses.size(), size_t(Circle::N + 1));
  Pose3D last = optimized.poses.back();
  EXPECT_DOUBLE_EQ(last.timestamp, double(Circle::N));
  Eigen::Vector3d err = last.t - Circle::truthPose(Circle::N).translation();
  EXPECT_LT(err.norm(), 0.1);  // 回环后末帧回到起点误差 < 10cm
  EXPECT_EQ(backend.keyCount(), size_t(Circle::N + 1));
}
```

- [ ] **Step 2: 运行确认失败**

在 `slam_core/CMakeLists.txt` 的 `src/version.cpp` 后加 `src/gtsam_backend.cpp`；在 `slam_tests/CMakeLists.txt` 追加 `test_gtsam_backend.cpp`；然后构建：
```bash
cd /mnt/d/slam/zkyd_mola
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j$(nproc) 2>&1 | tail -5
```
Expected: `fatal error: slam_core/gtsam_backend.hpp: No such file or directory`。

- [ ] **Step 3: 实现（pimpl 保持头文件轻量）**

创建 `slam_core/include/slam_core/gtsam_backend.hpp`：
```cpp
#pragma once
#include "slam_core/module.hpp"
#include <memory>

namespace zkyd {

struct GtsamBackendImpl;

class GtsamBackend : public BackendModule {
 public:
  GtsamBackend();
  ~GtsamBackend() override;

  void configure(const YAML::Node& cfg) override;
  void start() override;
  void stop() override;
  std::string name() const override { return "gtsam_backend"; }

  void addConstraint(const RelativeConstraint& c) override;
  void optimize() override;

  size_t graphSize() const;
  size_t keyCount() const;

 private:
  int keyOf(double ts);
  std::unique_ptr<GtsamBackendImpl> impl_;
};

}  // namespace zkyd
```

创建 `slam_core/src/gtsam_backend.cpp`：
```cpp
#include "slam_core/gtsam_backend.hpp"
#include <gtsam/base/Matrix.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/PriorFactor.h>
#include <algorithm>
#include <map>

namespace zkyd {

namespace {
gtsam::Pose3 toGtsamPose(const Pose3D& p) {
  return gtsam::Pose3(gtsam::Rot3(p.q), gtsam::Point3(p.t.x(), p.t.y(), p.t.z()));
}

Pose3D fromGtsamPose(const gtsam::Pose3& p, double ts) {
  Pose3D r;
  r.q = Eigen::Quaterniond(p.rotation().toQuaternion());
  r.t = Eigen::Vector3d(p.translation().x(), p.translation().y(), p.translation().z());
  r.timestamp = ts;
  return r;
}

gtsam::Matrix toGtsamInfo(const Eigen::Matrix<double, 6, 6>& info) {
  gtsam::Matrix m(6, 6);
  for (int i = 0; i < 6; ++i)
    for (int j = 0; j < 6; ++j) m(i, j) = info(i, j);
  return m;
}
}  // namespace

struct GtsamBackendImpl {
  gtsam::NonlinearFactorGraph graph;
  gtsam::Values initial;
  std::map<double, int> keyByTs;
  std::map<int, double> tsByKey;
  int maxBeforeOpt = 10;
  int pending = 0;
  size_t graphSize = 0;
};

GtsamBackend::GtsamBackend() : impl_(std::make_unique<GtsamBackendImpl>()) {}
GtsamBackend::~GtsamBackend() = default;

void GtsamBackend::configure(const YAML::Node& cfg) {
  if (cfg["optimize_every_n"]) impl_->maxBeforeOpt = cfg["optimize_every_n"].as<int>();
}

void GtsamBackend::start() {
  impl_->graph = gtsam::NonlinearFactorGraph();
  impl_->initial = gtsam::Values();
  impl_->keyByTs.clear();
  impl_->tsByKey.clear();
  impl_->pending = 0;
  impl_->graphSize = 0;
}

void GtsamBackend::stop() {}

int GtsamBackend::keyOf(double ts) {  // 仅内部使用（.cpp 内声明在下方）
  auto it = impl_->keyByTs.find(ts);
  if (it != impl_->keyByTs.end()) return it->second;
  const int k = static_cast<int>(impl_->keyByTs.size());
  impl_->keyByTs[ts] = k;
  impl_->tsByKey[k] = ts;
  impl_->initial.insert(k, gtsam::Pose3());
  if (k == 0) {  // 首帧强先验，消解全局自由度
    impl_->graph.addPrior(k, gtsam::Pose3(),
                          gtsam::noiseModel::Gaussian::Information(gtsam::I_6x6 * 1e6));
    impl_->graphSize++;
  }
  return k;
}

void GtsamBackend::addConstraint(const RelativeConstraint& c) {
  const int kf = keyOf(c.ts_from);
  const int kt = keyOf(c.ts_to);
  auto noise = gtsam::noiseModel::Gaussian::Information(
      toGtsamInfo((c.info + c.info.transpose()) * 0.5));  // 对称化防御
  if (c.type == ConstraintType::PRIOR) {
    impl_->graph.addPrior(kt, toGtsamPose(c.delta), noise);
  } else {
    impl_->graph.add(gtsam::BetweenFactor<gtsam::Pose3>(kf, kt, toGtsamPose(c.delta), noise));
  }
  impl_->graphSize = impl_->graph.size();
  if (++impl_->pending >= impl_->maxBeforeOpt) optimize();
}

void GtsamBackend::optimize() {
  if (impl_->graph.size() == 0) return;
  gtsam::LevenbergMarquardtOptimizer opt(impl_->graph, impl_->initial);
  impl_->initial = opt.optimize();
  impl_->pending = 0;

  Trajectory traj;
  traj.poses.reserve(impl_->tsByKey.size());
  for (const auto& [k, ts] : impl_->tsByKey) {
    traj.poses.push_back(fromGtsamPose(impl_->initial.at<gtsam::Pose3>(k), ts));
  }
  std::sort(traj.poses.begin(), traj.poses.end(),
            [](const Pose3D& a, const Pose3D& b) { return a.timestamp < b.timestamp; });
  emitTrajectory(traj);
}

size_t GtsamBackend::graphSize() const { return impl_->graphSize; }
size_t GtsamBackend::keyCount() const { return impl_->keyByTs.size(); }

}  // namespace zkyd
```

- [ ] **Step 4: 构建测试通过**

```bash
cd /mnt/d/slam/zkyd_mola
cmake --build build -j$(nproc)
ctest --test-dir build --output-on-failure
```
Expected: 10 个测试全部 PASS（新测试断言回环修正 < 10cm、优化前漂移 > 1m、轨迹 41 帧按时间戳排序）。

- [ ] **Step 5: 提交**

```bash
git add slam_core slam_tests
git commit -m "feat: GTSAM 因子图后端（里程计/回环因子+首帧先验+LM优化）"
```

---

### Task 9: ScanContext 索引（回环粗检索算法）

**Files:**
- Create: `slam_core/include/slam_core/scan_context.hpp`
- Create: `slam_core/src/scan_context.cpp`
- Create: `slam_tests/test_scan_context.cpp`
- Modify: `slam_core/CMakeLists.txt`
- Modify: `slam_tests/CMakeLists.txt`

**Interfaces:**
- Consumes: `PointCloud`（Task 6）
- Produces（Task 10 模块包装消费）：
  - `struct ScanContextParams { int n_rings=20; int n_sectors=60; double max_radius=80.0; double score_threshold=0.6; double min_ts_gap=5.0; }`
  - `struct ContextCandidate { double ts; double score; }`
  - `class ScanContextIndex { void configure(const ScanContextParams&); void add(double ts, const PointCloud&); std::optional<ContextCandidate> query(double ts, const PointCloud&) const; double similarity(const Eigen::MatrixXd& a, const Eigen::MatrixXd& b) const; Eigen::MatrixXd computeContext(const PointCloud&) const; size_t size() const; }`
  - 相似度语义：`similarity ∈ [-1,1]`，相同场景（含旋转对齐）→ 1.0；`query` 跳过 `|ts - entry.ts| < min_ts_gap` 的条目，返回分数 ≥ `score_threshold` 的最高分候选

- [ ] **Step 1: 写失败测试**

创建 `slam_tests/test_scan_context.cpp`：
```cpp
#include <gtest/gtest.h>
#include "slam_core/scan_context.hpp"
#include <cmath>

using namespace zkyd;

namespace {
// 合成"场景"点云：5 环 × 16 方位角的星形；cell_id 决定每环删除哪些方位角
// （(k+cell_id)%3==0 的删除）→ 不同 cell_id 支撑集不同 → 相似度 ≈ 0.48，
// 同 cell_id → 1.0（保证场景可分；匹配阈值取 0.85）
PointCloud makeSceneCloud(double ts, int cell_id) {
  PointCloud c;
  c.timestamp = ts;
  for (int ring = 0; ring < 5; ++ring) {
    const double r = 2.0 + ring * 4.0;
    const double z = 0.5 + ring * 0.4;
    for (int k = 0; k < 16; ++k) {
      if ((k + cell_id) % 3 == 0) continue;
      const double az = 2.0 * M_PI * k / 16.0;
      c.points.push_back({float(r * std::cos(az)), float(r * std::sin(az)), float(z), 0.f});
    }
  }
  return c;
}

// 单面墙合成点云：x ∈ [0.5, 5]，y=0
PointCloud makeWallCloud(double ts) {
  PointCloud c;
  c.timestamp = ts;
  for (int i = 0; i < 30; ++i)
    for (int j = 0; j < 5; ++j)
      c.points.push_back({0.5f + 0.15f * i, 0.f, 0.1f * j, 0.f});
  return c;
}
}  // namespace

TEST(ScanContext, SamePlaceHighScore) {
  ScanContextIndex index;
  ScanContextParams p;
  p.score_threshold = 0.7;
  p.min_ts_gap = 5.0;
  index.configure(p);
  index.add(0.0, makeSceneCloud(0.0, 0));
  auto cand = index.query(100.0, makeSceneCloud(100.0, 0));
  ASSERT_TRUE(cand.has_value());
  EXPECT_DOUBLE_EQ(cand->ts, 0.0);
  EXPECT_GT(cand->score, 0.9);
}

TEST(ScanContext, DifferentPlaceLowScore) {
  ScanContextIndex index;
  ScanContextParams p;
  p.score_threshold = 0.7;
  p.min_ts_gap = 5.0;
  index.configure(p);
  index.add(0.0, makeSceneCloud(0.0, 0));
  auto cand = index.query(100.0, makeWallCloud(100.0));
  EXPECT_FALSE(cand.has_value());  // 分数低于阈值 → 无候选
}

TEST(ScanContext, RejectsTemporallyRecent) {
  ScanContextIndex index;
  ScanContextParams p;
  p.score_threshold = 0.7;
  p.min_ts_gap = 5.0;
  index.configure(p);
  index.add(0.0, makeSceneCloud(0.0, 0));
  index.add(1.0, makeSceneCloud(1.0, 0));
  EXPECT_FALSE(index.query(2.0, makeSceneCloud(2.0, 0)).has_value());
  EXPECT_TRUE(index.query(10.0, makeSceneCloud(10.0, 0)).has_value());
}

TEST(ScanContext, RotationInvariant) {
  ScanContextIndex index;
  ScanContextParams p;
  p.score_threshold = 0.7;
  p.min_ts_gap = 5.0;
  index.configure(p);
  index.add(0.0, makeSceneCloud(0.0, 0));
  // 旋转 30° 后同样场景 → 列移位对齐，相似度仍高
  PointCloud rotated = makeSceneCloud(100.0, 0);
  const double rot = M_PI / 6.0;
  for (auto& pt : rotated.points) {
    const float x = pt.x, y = pt.y;
    pt.x = float(x * std::cos(rot) - y * std::sin(rot));
    pt.y = float(x * std::sin(rot) + y * std::cos(rot));
  }
  auto cand = index.query(100.0, rotated);
  ASSERT_TRUE(cand.has_value());
  EXPECT_GT(cand->score, 0.9);
}
```

- [ ] **Step 2: 运行确认失败**

在 `slam_core/CMakeLists.txt` 加 `src/scan_context.cpp`；`slam_tests/CMakeLists.txt` 加 `test_scan_context.cpp`；构建：
```bash
cd /mnt/d/slam/zkyd_mola
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j$(nproc) 2>&1 | tail -5
```
Expected: `fatal error: slam_core/scan_context.hpp: No such file or directory`。

- [ ] **Step 3: 实现**

创建 `slam_core/include/slam_core/scan_context.hpp`：
```cpp
#pragma once
#include "slam_core/datatypes.hpp"
#include <Eigen/Dense>
#include <optional>
#include <vector>

namespace zkyd {

struct ScanContextParams {
  int n_rings = 20;
  int n_sectors = 60;
  double max_radius = 80.0;
  double score_threshold = 0.6;
  double min_ts_gap = 5.0;  // 候选与查询帧最小时间差（运动学防假）
};

struct ContextCandidate {
  double ts;
  double score;
};

class ScanContextIndex {
 public:
  void configure(const ScanContextParams& p) { params_ = p; }
  void add(double ts, const PointCloud& cloud);
  std::optional<ContextCandidate> query(double ts, const PointCloud& cloud) const;
  double similarity(const Eigen::MatrixXd& a, const Eigen::MatrixXd& b) const;
  Eigen::MatrixXd computeContext(const PointCloud& cloud) const;
  size_t size() const { return entries_.size(); }

 private:
  struct Entry {
    double ts;
    Eigen::MatrixXd context;
  };
  ScanContextParams params_;
  std::vector<Entry> entries_;
};

}  // namespace zkyd
```

创建 `slam_core/src/scan_context.cpp`：
```cpp
#include "slam_core/scan_context.hpp"
#include <algorithm>
#include <cmath>

namespace zkyd {

Eigen::MatrixXd ScanContextIndex::computeContext(const PointCloud& cloud) const {
  Eigen::MatrixXd ctx = Eigen::MatrixXd::Zero(params_.n_rings, params_.n_sectors);
  for (const auto& p : cloud.points) {
    const double r = std::hypot(p.x, p.y);
    if (r > params_.max_radius) continue;
    const int ring =
        std::min(params_.n_rings - 1,
                 static_cast<int>(r / params_.max_radius * params_.n_rings));
    const double az = std::atan2(p.y, p.x);
    const int sec = static_cast<int>((az + M_PI) / (2.0 * M_PI) * params_.n_sectors) %
                    params_.n_sectors;
    if (p.z > ctx(ring, sec)) ctx(ring, sec) = p.z;  // 每 bin 取最大 z
  }
  return ctx;
}

double ScanContextIndex::similarity(const Eigen::MatrixXd& a,
                                    const Eigen::MatrixXd& b) const {
  const int ns = params_.n_sectors;
  double best_dist = 1e9;
  for (int shift = 0; shift < ns; ++shift) {
    double dist = 0.0;
    for (int r = 0; r < params_.n_rings; ++r) {
      const double na = a.row(r).norm();
      const double nb = b.row(r).norm();
      if (na < 1e-12 || nb < 1e-12) continue;  // 空环跳过
      double dot = 0.0;
      for (int s = 0; s < ns; ++s) dot += a(r, s) * b(r, (s + shift) % ns);
      dist += 1.0 - dot / (na * nb);  // 环距离 ∈ [0,2]
    }
    best_dist = std::min(best_dist, dist / params_.n_rings);
  }
  return 1.0 - best_dist;  // 相似度：相同 → 1.0
}

void ScanContextIndex::add(double ts, const PointCloud& cloud) {
  entries_.push_back({ts, computeContext(cloud)});
}

std::optional<ContextCandidate> ScanContextIndex::query(double ts,
                                                        const PointCloud& cloud) const {
  const Eigen::MatrixXd ctx = computeContext(cloud);
  std::optional<ContextCandidate> best;
  for (const auto& e : entries_) {
    if (std::abs(e.ts - ts) < params_.min_ts_gap) continue;
    const double s = similarity(ctx, e.context);
    if (s >= params_.score_threshold && (!best || s > best->score)) {
      best = ContextCandidate{e.ts, s};
    }
  }
  return best;
}

}  // namespace zkyd
```

- [ ] **Step 4: 构建测试通过**

```bash
cd /mnt/d/slam/zkyd_mola
cmake --build build -j$(nproc)
ctest --test-dir build --output-on-failure
```
Expected: 14 个测试全部 PASS。

- [ ] **Step 5: 提交**

```bash
git add slam_core slam_tests
git commit -m "feat: ScanContext 回环粗检索（环键相似度+时间间隔防假）"
```

---

### Task 10: ScanContextReloc 模块（回环模块包装）

**Files:**
- Create: `slam_core/include/slam_core/reloc_scancontext.hpp`
- Create: `slam_core/src/reloc_scancontext.cpp`
- Create: `slam_tests/test_reloc_scancontext.cpp`
- Modify: `slam_core/CMakeLists.txt`
- Modify: `slam_tests/CMakeLists.txt`

**Interfaces:**
- Consumes: `RelocalizationModule`（Task 7）、`ScanContextIndex`（Task 9）
- Produces（Task 11 引擎装配为 `scancontext_reloc`）：
  - `class ScanContextReloc : public RelocalizationModule`，name() = `"scancontext_reloc"`
  - YAML 配置键：`n_rings / n_sectors / max_radius / score_threshold / min_ts_gap / min_query_interval`
  - 行为：`feedLMR` 入库（并记录帧位姿）；`query(lmr)` 距上次查询 ≥ `min_query_interval` 才执行，命中则发射 `LOOP` 约束：`ts_from=候选帧 ts`、`ts_to=当前帧 ts`、`delta=identity`（Phase 1 近似：重访位姿相同；Phase 2 由 ICP 精配准替换）、`info=100*score*I6`

- [ ] **Step 1: 写失败测试**

创建 `slam_tests/test_reloc_scancontext.cpp`：
```cpp
#include <gtest/gtest.h>
#include "slam_core/reloc_scancontext.hpp"
#include <cmath>

using namespace zkyd;

namespace {
PointCloud makeSceneCloud(double ts, int cell_id) {
  PointCloud c;
  c.timestamp = ts;
  for (int ring = 0; ring < 5; ++ring) {
    const double r = 2.0 + ring * 4.0;
    const double z = 0.5 + ring * 0.4;
    for (int k = 0; k < 16; ++k) {
      if ((k + cell_id) % 3 == 0) continue;  // cell 不同 → 支撑集不同 → 相似度显著低于同 cell（1.0）；实测相邻 cell ≈0.858
      const double az = 2.0 * M_PI * k / 16.0;
      c.points.push_back({float(r * std::cos(az)), float(r * std::sin(az)), float(z), 0.f});
    }
  }
  return c;
}

LMR makeLMR(double ts, const PointCloud& cloud, const Eigen::Vector3d& t) {
  LMR lmr;
  lmr.pose.timestamp = ts;
  lmr.pose.t = t;
  lmr.cloud = cloud;
  return lmr;
}
}  // namespace

TEST(ScanContextReloc, EmitsLoopConstraintOnRevisit) {
  ScanContextReloc reloc;
  YAML::Node cfg;
  cfg["score_threshold"] = 0.7;
  cfg["min_ts_gap"] = 5.0;
  cfg["min_query_interval"] = 0.0;  // 每次 query 都执行
  reloc.configure(cfg);
  reloc.start();

  std::vector<RelativeConstraint> got;
  reloc.setConstraintCallback([&](const RelativeConstraint& c) { got.push_back(c); });

  reloc.feedLMR(makeLMR(0.0, makeSceneCloud(0.0, 0), Eigen::Vector3d::Zero()));
  // 不同场景帧：cell_id 1 vs 0 相似度实测 ≈0.858 > 阈值 0.7——本测试不靠相似度分离，
  // 靠 min_ts_gap=5 拒绝（帧 0 与帧 1 时间差 1s < 5s，无候选）
  reloc.feedLMR(makeLMR(1.0, makeSceneCloud(1.0, 1), Eigen::Vector3d(1, 0, 0)));
  reloc.query(makeLMR(1.0, makeSceneCloud(1.0, 1), Eigen::Vector3d(1, 0, 0)));
  EXPECT_TRUE(got.empty());

  // 重访帧 0（同 cell_id、时间间隔 ≥ min_ts_gap）
  reloc.feedLMR(makeLMR(10.0, makeSceneCloud(10.0, 0), Eigen::Vector3d(2, 0, 0)));
  reloc.query(makeLMR(10.0, makeSceneCloud(10.0, 0), Eigen::Vector3d(2, 0, 0)));

  ASSERT_EQ(got.size(), 1u);
  EXPECT_EQ(got[0].type, ConstraintType::LOOP);
  EXPECT_DOUBLE_EQ(got[0].ts_from, 0.0);
  EXPECT_DOUBLE_EQ(got[0].ts_to, 10.0);
  EXPECT_TRUE(got[0].delta.toIsometry().isApprox(Eigen::Isometry3d::Identity(), 1e-12));
  EXPECT_GT(got[0].info(0, 0), 0.0);  // 分数加权的正信息
}

TEST(ScanContextReloc, RespectsQueryInterval) {
  ScanContextReloc reloc;
  YAML::Node cfg;
  cfg["score_threshold"] = 0.7;
  cfg["min_ts_gap"] = 5.0;
  cfg["min_query_interval"] = 10.0;  // 间隔不足 → 不查询
  reloc.configure(cfg);
  reloc.start();

  int n = 0;
  reloc.setConstraintCallback([&](const RelativeConstraint&) { n++; });
  reloc.feedLMR(makeLMR(0.0, makeSceneCloud(0.0, 0), Eigen::Vector3d::Zero()));
  reloc.query(makeLMR(2.0, makeSceneCloud(2.0, 0), Eigen::Vector3d(1, 0, 0)));
  reloc.query(makeLMR(4.0, makeSceneCloud(4.0, 0), Eigen::Vector3d(1, 0, 0)));
  EXPECT_EQ(n, 0);  // 2.0-0.0=2 < 10，4.0-2.0=2 < 10 → 均被抑制
}
```

- [ ] **Step 2: 运行确认失败**

构建（`slam_core/CMakeLists.txt` 加 `src/reloc_scancontext.cpp`，`slam_tests/CMakeLists.txt` 加 `test_reloc_scancontext.cpp`）：
```bash
cd /mnt/d/slam/zkyd_mola
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j$(nproc) 2>&1 | tail -5
```
Expected: `fatal error: slam_core/reloc_scancontext.hpp: No such file or directory`。

- [ ] **Step 3: 实现**

创建 `slam_core/include/slam_core/reloc_scancontext.hpp`：
```cpp
#pragma once
#include "slam_core/module.hpp"
#include "slam_core/scan_context.hpp"
#include <map>

namespace zkyd {

class ScanContextReloc : public RelocalizationModule {
 public:
  void configure(const YAML::Node& cfg) override;
  void start() override;
  void stop() override;
  std::string name() const override { return "scancontext_reloc"; }
  void feedLMR(const LMR& lmr) override;
  void query(const LMR& lmr) override;
  size_t dbSize() const { return index_.size(); }

 private:
  ScanContextIndex index_;
  ScanContextParams params_;
  double last_query_ts_ = -1.0;
  double min_query_interval_ = 2.0;
  std::map<double, Pose3D> pose_by_ts_;
};

}  // namespace zkyd
```

创建 `slam_core/src/reloc_scancontext.cpp`：
```cpp
#include "slam_core/reloc_scancontext.hpp"

namespace zkyd {

void ScanContextReloc::configure(const YAML::Node& cfg) {
  if (cfg["n_rings"]) params_.n_rings = cfg["n_rings"].as<int>();
  if (cfg["n_sectors"]) params_.n_sectors = cfg["n_sectors"].as<int>();
  if (cfg["max_radius"]) params_.max_radius = cfg["max_radius"].as<double>();
  if (cfg["score_threshold"]) params_.score_threshold = cfg["score_threshold"].as<double>();
  if (cfg["min_ts_gap"]) params_.min_ts_gap = cfg["min_ts_gap"].as<double>();
  if (cfg["min_query_interval"]) min_query_interval_ = cfg["min_query_interval"].as<double>();
  index_.configure(params_);
}

void ScanContextReloc::start() { last_query_ts_ = -1.0; }

void ScanContextReloc::stop() {}

void ScanContextReloc::feedLMR(const LMR& lmr) {
  index_.add(lmr.pose.timestamp, lmr.cloud);
  pose_by_ts_[lmr.pose.timestamp] = lmr.pose;
}

void ScanContextReloc::query(const LMR& lmr) {
  if (lmr.pose.timestamp - last_query_ts_ < min_query_interval_) return;
  last_query_ts_ = lmr.pose.timestamp;

  auto cand = index_.query(lmr.pose.timestamp, lmr.cloud);
  if (!cand) return;

  RelativeConstraint c;
  c.type = ConstraintType::LOOP;
  c.ts_from = cand->ts;
  c.ts_to = lmr.pose.timestamp;
  c.delta = Pose3D{};  // Phase 1：重访位姿近似相同；Phase 2 由 ICP 精配准替换
  c.info = Eigen::Matrix<double, 6, 6>::Identity() * (100.0 * cand->score);
  emitConstraint(c);
}

}  // namespace zkyd
```

- [ ] **Step 4: 构建测试通过**

```bash
cd /mnt/d/slam/zkyd_mola
cmake --build build -j$(nproc)
ctest --test-dir build --output-on-failure
```
Expected: 16 个测试全部 PASS。

- [ ] **Step 5: 提交**

```bash
git add slam_core slam_tests
git commit -m "feat: ScanContextReloc 回环模块（触发式查询+身份约束发射）"
```

---

### Task 11: Engine 引擎 + 模块注册表 + 演示模块 + 示例配置

**Files:**
- Create: `slam_core/include/slam_core/engine.hpp`
- Create: `slam_core/src/engine.cpp`
- Create: `slam_core/include/slam_core/dummy_odom.hpp`
- Create: `slam_core/src/dummy_odom.cpp`
- Create: `slam_core/include/slam_core/dummy_map.hpp`
- Create: `slam_core/src/dummy_map.cpp`
- Create: `config/demo_synthetic.yaml`
- Create: `slam_tests/test_engine.cpp`
- Modify: `slam_core/CMakeLists.txt`
- Modify: `slam_tests/CMakeLists.txt`

**Interfaces:**
- Consumes: `Module`（Task 7）、`GtsamBackend`（Task 8）、`ScanContextReloc`（Task 10）
- Produces（Task 12 e2e 消费）：
  - `class Engine { static void registerModule(const std::string&, ModuleFactory); bool loadConfig(const std::string& yaml_path); void start(); void stop(); void feedSensor(const SensorData&); bool degraded(int kind) const; size_t loopCount() const; const Trajectory& rawTrajectory() const; const Trajectory& optimizedTrajectory() const; const std::vector<LMR>& processedLmrs() const; void setResultCallback(std::function<void(const Trajectory&)>); }`，`enum class ModuleKind { ODOMETRY=0, RELOCALIZATION=1, BACKEND=2, GLOBAL_MAP=3 }`
  - 内置模块名：`dummy_odom`、`scancontext_reloc`、`gtsam_backend`、`dummy_map`
  - YAML 结构：`engine:` 段声明四模块名字；`modules:` 段给各模块配置
  - `DummyOdom`（name=`"dummy_odom"`）YAML 键：`path:"square" / side / dt / steps_per_side / n_loop_frames / odom_noise_std / seed`；正方形轨迹 + 末尾原地重访帧；`odomTrajectory()`（噪声里程计）、`truthTrajectory()`（真值）供测试
  - `DummyGlobalMap`（name=`"dummy_map"`）：`update` 累加下采样点云；`cloudSize()`、`lastTrajectory()`

- [ ] **Step 1: 写失败测试**

创建 `slam_tests/test_engine.cpp`：
```cpp
#include <gtest/gtest.h>
#include "slam_core/engine.hpp"
#include <fstream>
#include <cstdio>

using namespace zkyd;

#ifndef ZKYD_SOURCE_DIR
#error "ZKYD_SOURCE_DIR 编译宏缺失（slam_tests/CMakeLists.txt 应定义）"
#endif

namespace {
std::string writeTempYaml(const std::string& content) {
  static int n = 0;
  const std::string path = "/tmp/zkyd_engine_test_" + std::to_string(n++) + ".yaml";
  std::ofstream f(path);
  f << content;
  return path;
}

// 顺序发射指定时间戳 LMR 的测试模块
class SeqOdom : public OdometryModule {
 public:
  void configure(const YAML::Node& cfg) override {
    for (const auto& v : cfg["timestamps"]) ts_.push_back(v.as<double>());
  }
  void start() override {}
  void stop() override {}
  std::string name() const override { return "seq_odom"; }
  void feedSensors(const SensorData&) override {
    if (idx_ < ts_.size()) {
      LMR lmr;
      lmr.pose.timestamp = ts_[idx_++];
      lmr.pose.t = Eigen::Vector3d(double(idx_), 0, 0);
      lmr.cloud.points = {{1.f, 1.f, 1.f, 0.f}};
      emitLmr(lmr);
    }
  }
  std::vector<double> ts_;
  size_t idx_ = 0;
};

// 第一次调用抛异常、之后正常的模块（故障隔离测试）
class FlakyOdom : public OdometryModule {
 public:
  void configure(const YAML::Node&) override {}
  void start() override {}
  void stop() override {}
  std::string name() const override { return "flaky_odom"; }
  void feedSensors(const SensorData&) override {
    if (!thrown_) {
      thrown_ = true;
      throw std::runtime_error("boom");
    }
    LMR lmr;
    lmr.pose.timestamp = t_++;
    lmr.cloud.points = {{1.f, 1.f, 1.f, 0.f}};
    emitLmr(lmr);
  }
  bool thrown_ = false;
  double t_ = 0.0;
};
}  // namespace

TEST(Engine, LoadsConfigAndWiresModules) {
  Engine engine;
  ASSERT_TRUE(engine.loadConfig(std::string(ZKYD_SOURCE_DIR) + "config/demo_synthetic.yaml"));
  engine.start();
  for (int i = 0; i < 5; ++i) engine.feedSensor(SensorData{});
  engine.stop();
  EXPECT_GT(engine.processedLmrs().size(), 0u);
  EXPECT_GT(engine.optimizedTrajectory().poses.size(), 0u);
}

TEST(Engine, SortsOutOfOrderTimestamps) {
  Engine::registerModule("seq_odom", []() { return std::make_unique<SeqOdom>(); });
  Engine engine;
  const std::string yaml = R"(
engine:
  odometry: seq_odom
  relocalization: scancontext_reloc
  backend: gtsam_backend
  global_map: dummy_map
modules:
  seq_odom:
    timestamps: [0.1, 3.0, 2.0, 1.5]
  scancontext_reloc:
    score_threshold: 0.7
    min_ts_gap: 1000.0
    min_query_interval: 1000.0
  gtsam_backend:
    optimize_every_n: 2
)";
  const std::string path = writeTempYaml(yaml);
  ASSERT_TRUE(engine.loadConfig(path));
  std::remove(path.c_str());
  engine.start();
  for (int i = 0; i < 4; ++i) engine.feedSensor(SensorData{});
  engine.stop();

  const auto& lmrs = engine.processedLmrs();
  ASSERT_EQ(lmrs.size(), 4u);
  for (size_t i = 1; i < lmrs.size(); ++i) {
    EXPECT_LT(lmrs[i - 1].pose.timestamp, lmrs[i].pose.timestamp);
  }
  EXPECT_DOUBLE_EQ(lmrs[0].pose.timestamp, 0.1);
  EXPECT_DOUBLE_EQ(lmrs[3].pose.timestamp, 3.0);
}

TEST(Engine, IsolatesModuleFailures) {
  Engine::registerModule("flaky_odom", []() { return std::make_unique<FlakyOdom>(); });
  Engine engine;
  const std::string yaml = R"(
engine:
  odometry: flaky_odom
  relocalization: scancontext_reloc
  backend: gtsam_backend
  global_map: dummy_map
modules:
  flaky_odom: {}
  scancontext_reloc:
    score_threshold: 0.99
    min_query_interval: 1000.0
  gtsam_backend:
    optimize_every_n: 2
)";
  const std::string path = writeTempYaml(yaml);
  ASSERT_TRUE(engine.loadConfig(path));
  std::remove(path.c_str());
  engine.start();

  engine.feedSensor(SensorData{});  // 第 1 次抛异常 → 引擎应捕获并标记降级
  EXPECT_TRUE(engine.degraded(int(ModuleKind::ODOMETRY)));
  engine.feedSensor(SensorData{});  // 第 2 次正常 → 数据流恢复
  EXPECT_GT(engine.processedLmrs().size(), 0u);
  EXPECT_FALSE(engine.degraded(int(ModuleKind::BACKEND)));
  engine.stop();
}
```

- [ ] **Step 2: 运行确认失败**

修改两个 CMakeLists（slam_core 增加 `src/engine.cpp src/dummy_odom.cpp src/dummy_map.cpp`；slam_tests 增加 `test_engine.cpp` 并加编译宏）：
在 `slam_tests/CMakeLists.txt` 的 `gtest_discover_tests(slam_core_tests)` 之前加：
```cmake
target_compile_definitions(slam_core_tests PRIVATE
  ZKYD_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/../")
```
构建：
```bash
cd /mnt/d/slam/zkyd_mola
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j$(nproc) 2>&1 | tail -5
```
Expected: `fatal error: slam_core/engine.hpp: No such file or directory`。

- [ ] **Step 3: 实现引擎头文件**

创建 `slam_core/include/slam_core/engine.hpp`：
```cpp
#pragma once
#include "slam_core/module.hpp"
#include <array>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>

namespace zkyd {

enum class ModuleKind { ODOMETRY = 0, RELOCALIZATION = 1, BACKEND = 2, GLOBAL_MAP = 3 };

class Engine {
 public:
  using ModuleFactory = std::function<std::unique_ptr<Module>()>;

  static void registerModule(const std::string& name, ModuleFactory factory);

  Engine();
  ~Engine();

  bool loadConfig(const std::string& yaml_path);
  void start();
  void stop();
  void feedSensor(const SensorData& sd);

  bool degraded(int kind) const;
  size_t loopCount() const { return loop_count_; }
  const Trajectory& rawTrajectory() const { return raw_traj_; }
  const Trajectory& optimizedTrajectory() const { return opt_traj_; }
  const std::vector<LMR>& processedLmrs() const { return processed_lmrs_; }
  void setResultCallback(std::function<void(const Trajectory&)> cb) {
    result_cb_ = std::move(cb);
  }

 private:
  void onLmr(const LMR& lmr);
  void onConstraint(const RelativeConstraint& c);
  void onTrajectory(const Trajectory& t);

  std::unique_ptr<OdometryModule> odom_;
  std::unique_ptr<RelocalizationModule> reloc_;
  std::unique_ptr<BackendModule> backend_;
  std::unique_ptr<GlobalMapModule> map_;

  std::vector<LMR> pending_;
  std::vector<LMR> processed_lmrs_;
  Trajectory raw_traj_;
  Trajectory opt_traj_;
  size_t loop_count_ = 0;
  int query_every_n_ = 5;
  int frames_since_query_ = 0;
  double last_processed_ts_ = -1.0;
  bool has_prev_ = false;
  Pose3D prev_pose_;
  std::array<bool, 4> degraded_{false, false, false, false};
  std::function<void(const Trajectory&)> result_cb_;
};

}  // namespace zkyd
```

- [ ] **Step 4: 实现演示模块**

创建 `slam_core/include/slam_core/dummy_odom.hpp`：
```cpp
#pragma once
#include "slam_core/module.hpp"
#include <random>

namespace zkyd {

// 合成里程计：正方形轨迹 + 末尾原地重访；噪声确定性（固定种子）
class DummyOdom : public OdometryModule {
 public:
  void configure(const YAML::Node& cfg) override;
  void start() override;
  void stop() override;
  std::string name() const override { return "dummy_odom"; }
  void feedSensors(const SensorData&) override;

  const Trajectory& odomTrajectory() const { return odom_traj_; }
  const Trajectory& truthTrajectory() const { return truth_traj_; }

 private:
  PointCloud makeCloud(const Pose3D& pose) const;  // 位置网格相关"场景"
  void emitNext();

  double side_ = 10.0;
  double dt_ = 0.1;
  int steps_per_side_ = 25;
  int n_loop_frames_ = 20;
  double odom_noise_std_ = 0.08;
  unsigned seed_ = 42;

  int frame_ = 0;
  double ts_ = 0.0;
  Pose3D cur_pose_;
  Pose3D truth_pose_;
  Trajectory odom_traj_;
  Trajectory truth_traj_;
  std::mt19937 gen_;
};

}  // namespace zkyd
```

创建 `slam_core/src/dummy_odom.cpp`：
```cpp
#include "slam_core/dummy_odom.hpp"
#include <cmath>

namespace zkyd {

void DummyOdom::configure(const YAML::Node& cfg) {
  if (cfg["side"]) side_ = cfg["side"].as<double>();
  if (cfg["dt"]) dt_ = cfg["dt"].as<double>();
  if (cfg["steps_per_side"]) steps_per_side_ = cfg["steps_per_side"].as<int>();
  if (cfg["n_loop_frames"]) n_loop_frames_ = cfg["n_loop_frames"].as<int>();
  if (cfg["odom_noise_std"]) odom_noise_std_ = cfg["odom_noise_std"].as<double>();
  if (cfg["seed"]) seed_ = cfg["seed"].as<unsigned>();
}

void DummyOdom::start() {
  gen_.seed(seed_);
  frame_ = 0;
  ts_ = 0.0;
  cur_pose_ = Pose3D{};
  truth_pose_ = Pose3D{};
  odom_traj_.poses.clear();
  truth_traj_.poses.clear();
}

void DummyOdom::stop() {}

// 位置网格相关"场景"：网格单元 → 5 组方位角删减模式之一（mod-5 删减，
// 每组删 (k+res)%5==0 的方位角，保留 12-13 个）。
// 分组依据（探针实测，max_radius=50）：跨模式相似度最大 0.872（res0×res4），
// 同模式 = 1.0；阈值取 0.90 可靠分离。分组原则：同一边的相邻单元共享模式
// （时间间隔 < min_ts_gap=5s 会被回环模块拒绝），跨边单元必为不同模式：
//   (0,0)→0（side1 起点 / side4 收尾 / 重访帧，真实起点邻域）；
//   (1,0)→1, (2,0)→1； (2,1)→2, (2,2)→2； (1,2)→3, (0,2)→3； (0,1)→4；
//   (1,1)→4（e2e 轨迹不经过，任意安全值）。
PointCloud DummyOdom::makeCloud(const Pose3D& pose) const {
  const int ix = int(std::llround(pose.t.x() / 5.0));
  const int iy = int(std::llround(pose.t.y() / 5.0));
  const int cell_id = ix * 3 + iy;  // 0..8
  static const int residue_of[9] = {0, 4, 3, 1, 4, 3, 1, 2, 2};
  const int res = residue_of[cell_id % 9];
  PointCloud c;
  c.timestamp = pose.timestamp;
  for (int ring = 0; ring < 5; ++ring) {
    const double r = 2.0 + ring * 4.0;
    const double z = 0.5 + ring * 0.4;
    for (int k = 0; k < 16; ++k) {
      if ((k + res) % 5 == 0) continue;
      const double az = 2.0 * M_PI * k / 16.0;
      c.points.push_back({float(r * std::cos(az)), float(r * std::sin(az)), float(z), 0.f});
    }
  }
  return c;
}

void DummyOdom::emitNext() {
  LMR lmr;
  lmr.pose = cur_pose_;
  lmr.pose.timestamp = ts_;
  lmr.cloud = makeCloud(lmr.pose);
  emitLmr(lmr);
  odom_traj_.poses.push_back(lmr.pose);
  truth_traj_.poses.push_back(truth_pose_);
}

void DummyOdom::feedSensors(const SensorData&) {
  const int total = 4 * steps_per_side_ + n_loop_frames_;
  if (frame_ >= total) return;

  if (frame_ < 4 * steps_per_side_) {
    // 正方形四边：右→上→左→下
    const int side = frame_ / steps_per_side_;
    const int step = frame_ % steps_per_side_;
    const double dirs[4][2] = {{1, 0}, {0, 1}, {-1, 0}, {0, -1}};
    const double step_len = side_ / steps_per_side_;
    Eigen::Vector3d delta_t(dirs[side][0] * step_len, dirs[side][1] * step_len, 0.0);
    const double truth_delta = (side == 3 && step == steps_per_side_ - 1)
                                   ? 0.0  // 闭合步回到原点
                                   : step_len;
    (void)truth_delta;

    // 真值
    Eigen::Isometry3d truth_step = Eigen::Isometry3d::Identity();
    truth_step.translation() = delta_t;
    truth_pose_ = Pose3D::fromIsometry(truth_pose_.toIsometry() * truth_step, ts_ + dt_);

    // 噪声里程计
    std::normal_distribution<double> nd(0.0, odom_noise_std_);
    Eigen::Vector3d noisy_t = delta_t + Eigen::Vector3d(nd(gen_), nd(gen_), nd(gen_) * 0.1);
    Eigen::Isometry3d odom_step = Eigen::Isometry3d::Identity();
    odom_step.translation() = noisy_t;
    cur_pose_ = Pose3D::fromIsometry(cur_pose_.toIsometry() * odom_step, ts_ + dt_);
  } else {
    // 重访帧：原地（真值与噪声里程计都保持起点附近）
    std::normal_distribution<double> nd(0.0, odom_noise_std_);
    Eigen::Vector3d noisy_t(nd(gen_), nd(gen_), nd(gen_) * 0.1);
    Eigen::Isometry3d odom_step = Eigen::Isometry3d::Identity();
    odom_step.translation() = noisy_t;
    cur_pose_ = Pose3D::fromIsometry(cur_pose_.toIsometry() * odom_step, ts_ + dt_);
    truth_pose_ = Pose3D::fromIsometry(truth_pose_.toIsometry(), ts_ + dt_);
  }

  ts_ += dt_;
  frame_++;
  emitNext();
}

}  // namespace zkyd
```

创建 `slam_core/include/slam_core/dummy_map.hpp`：
```cpp
#pragma once
#include "slam_core/module.hpp"

namespace zkyd {

// 演示/测试用全局地图：体素下采样累加点云
class DummyGlobalMap : public GlobalMapModule {
 public:
  void configure(const YAML::Node&) override {}
  void start() override {}
  void stop() override {}
  std::string name() const override { return "dummy_map"; }
  void update(const Trajectory& traj, const std::vector<LMR>& lmrs) override;

  size_t cloudSize() const { return cloud_.points.size(); }
  const Trajectory& lastTrajectory() const { return last_traj_; }

 private:
  PointCloud cloud_;
  Trajectory last_traj_;
};

}  // namespace zkyd
```

创建 `slam_core/src/dummy_map.cpp`：
```cpp
#include "slam_core/dummy_map.hpp"

namespace zkyd {

void DummyGlobalMap::update(const Trajectory& traj, const std::vector<LMR>& lmrs) {
  last_traj_ = traj;
  for (const auto& lmr : lmrs) {
    const Eigen::Isometry3d T = lmr.pose.toIsometry();
    for (const auto& p : lmr.cloud.points) {
      const Eigen::Vector3d pw = T * Eigen::Vector3d(p.x, p.y, p.z);
      cloud_.points.push_back({float(pw.x()), float(pw.y()), float(pw.z()), 0.f});
    }
  }
  cloud_ = cloud_.downsampleVoxel(0.2f);
}

}  // namespace zkyd
```

- [ ] **Step 5: 实现引擎 .cpp 与示例配置**

创建 `slam_core/src/engine.cpp`：
```cpp
#include "slam_core/engine.hpp"
#include "slam_core/dummy_map.hpp"
#include "slam_core/dummy_odom.hpp"
#include "slam_core/gtsam_backend.hpp"
#include "slam_core/reloc_scancontext.hpp"
#include <yaml-cpp/yaml.h>
#include <algorithm>
#include <array>
#include <iostream>

namespace zkyd {

namespace {
std::map<std::string, Engine::ModuleFactory>& registry() {
  static std::map<std::string, Engine::ModuleFactory> reg;
  return reg;
}
}  // namespace

void Engine::registerModule(const std::string& name, ModuleFactory factory) {
  registry()[name] = std::move(factory);
}

namespace {
void ensureBuiltins() {
  static bool done = false;
  if (done) return;
  done = true;
  Engine::registerModule("dummy_odom", []() { return std::make_unique<DummyOdom>(); });
  Engine::registerModule("scancontext_reloc", []() { return std::make_unique<ScanContextReloc>(); });
  Engine::registerModule("gtsam_backend", []() { return std::make_unique<GtsamBackend>(); });
  Engine::registerModule("dummy_map", []() { return std::make_unique<DummyGlobalMap>(); });
}
}  // namespace

Engine::Engine() = default;
Engine::~Engine() = default;

bool Engine::loadConfig(const std::string& yaml_path) {
  ensureBuiltins();
  YAML::Node root;
  try {
    root = YAML::LoadFile(yaml_path);
  } catch (const std::exception& e) {
    std::cerr << "[engine] 配置加载失败: " << e.what() << std::endl;
    return false;
  }
  const auto& eng = root["engine"];
  if (!eng || !eng["odometry"] || !eng["relocalization"] || !eng["backend"] ||
      !eng["global_map"]) {
    std::cerr << "[engine] 配置缺少 engine 段（odometry/relocalization/backend/global_map）"
              << std::endl;
    return false;
  }
  const auto& mods = root["modules"];
  auto make = [&](const std::string& key) -> std::unique_ptr<Module> {
    const std::string name = eng[key].as<std::string>();
    auto it = registry().find(name);
    if (it == registry().end()) {
      std::cerr << "[engine] 未注册模块: " << name << std::endl;
      return nullptr;
    }
    auto m = it->second();
    if (m && mods && mods[name]) m->configure(mods[name]);
    return m;
  };

  odom_.reset(make("odometry"));
  reloc_.reset(make("relocalization"));
  backend_.reset(make("backend"));
  map_.reset(make("global_map"));
  if (!odom_ || !reloc_ || !backend_ || !map_) return false;

  odom_->setLmrCallback([this](const LMR& l) { onLmr(l); });
  reloc_->setConstraintCallback([this](const RelativeConstraint& c) { onConstraint(c); });
  backend_->setTrajectoryCallback([this](const Trajectory& t) { onTrajectory(t); });
  return true;
}

void Engine::start() {
  try { odom_->start(); } catch (...) { degraded_[0] = true; }
  try { reloc_->start(); } catch (...) { degraded_[1] = true; }
  try { backend_->start(); } catch (...) { degraded_[2] = true; }
  try { map_->start(); } catch (...) { degraded_[3] = true; }
  pending_.clear();
  processed_lmrs_.clear();
  raw_traj_.poses.clear();
  opt_traj_.poses.clear();
  loop_count_ = 0;
  last_processed_ts_ = -1.0;
  has_prev_ = false;
}

void Engine::stop() {
  try { backend_->optimize(); } catch (...) {}
  try { odom_->stop(); } catch (...) {}
  try { reloc_->stop(); } catch (...) {}
  try { backend_->stop(); } catch (...) {}
  try { map_->stop(); } catch (...) {}
}

void Engine::feedSensor(const SensorData& sd) {
  try {
    odom_->feedSensors(sd);
  } catch (const std::exception& e) {
    degraded_[int(ModuleKind::ODOMETRY)] = true;
    std::cerr << "[engine] odometry 模块异常（已降级）: " << e.what() << std::endl;
  } catch (...) {
    degraded_[int(ModuleKind::ODOMETRY)] = true;
    std::cerr << "[engine] odometry 模块未知异常（已降级）" << std::endl;
  }
}

void Engine::onLmr(const LMR& lmr) {
  pending_.push_back(lmr);
  std::sort(pending_.begin(), pending_.end(),
            [](const LMR& a, const LMR& b) { return a.pose.timestamp < b.pose.timestamp; });
  for (const auto& m : pending_) {
    if (m.pose.timestamp <= last_processed_ts_) continue;
    last_processed_ts_ = m.pose.timestamp;

    processed_lmrs_.push_back(m);
    raw_traj_.poses.push_back(m.pose);

    if (has_prev_) {
      RelativeConstraint c;
      c.type = ConstraintType::ODOM;
      c.ts_from = prev_pose_.timestamp;
      c.ts_to = m.pose.timestamp;
      c.delta = m.pose.relativeTo(prev_pose_);
      c.info = Eigen::Matrix<double, 6, 6>::Identity();
      try {
        backend_->addConstraint(c);
      } catch (const std::exception& e) {
        degraded_[int(ModuleKind::BACKEND)] = true;
        std::cerr << "[engine] backend 异常: " << e.what() << std::endl;
      }
    }
    prev_pose_ = m.pose;
    has_prev_ = true;

    try {
      reloc_->feedLMR(m);
    } catch (const std::exception& e) {
      degraded_[int(ModuleKind::RELOCALIZATION)] = true;
      std::cerr << "[engine] relocalization 模块异常（已降级，系统按纯里程计运行）: "
                << e.what() << std::endl;
    }
    if (++frames_since_query_ >= query_every_n_) {
      frames_since_query_ = 0;
      try {
        reloc_->query(m);
      } catch (const std::exception& e) {
        degraded_[int(ModuleKind::RELOCALIZATION)] = true;
        std::cerr << "[engine] relocalization 查询异常: " << e.what() << std::endl;
      }
    }
  }
  pending_.clear();
}

void Engine::onConstraint(const RelativeConstraint& c) {
  if (c.type == ConstraintType::LOOP) loop_count_++;
  try {
    backend_->addConstraint(c);
  } catch (const std::exception& e) {
    degraded_[int(ModuleKind::BACKEND)] = true;
    std::cerr << "[engine] backend 添加约束异常: " << e.what() << std::endl;
  }
}

void Engine::onTrajectory(const Trajectory& t) {
  opt_traj_ = t;
  try {
    map_->update(t, processed_lmrs_);
  } catch (const std::exception& e) {
    degraded_[int(ModuleKind::GLOBAL_MAP)] = true;
    std::cerr << "[engine] global_map 模块异常: " << e.what() << std::endl;
  }
  if (result_cb_) result_cb_(t);
}

bool Engine::degraded(int kind) const {
  return kind >= 0 && kind < 4 && degraded_[size_t(kind)];
}

}  // namespace zkyd
```

创建 `config/demo_synthetic.yaml`：
```yaml
engine:
  odometry: dummy_odom
  relocalization: scancontext_reloc
  backend: gtsam_backend
  global_map: dummy_map

modules:
  dummy_odom:
    path: square
    side: 10.0
    dt: 0.1
    steps_per_side: 25
    n_loop_frames: 20
    odom_noise_std: 0.08
    seed: 42
  scancontext_reloc:
    n_rings: 20
    n_sectors: 60
    max_radius: 50.0
    score_threshold: 0.90
    min_ts_gap: 5.0
    min_query_interval: 2.0
  gtsam_backend:
    optimize_every_n: 10
```

注意：`engine.hpp` 的 include 列表需含 `<array>`（补进 Step 3 头文件）。

- [ ] **Step 6: 构建测试通过**

```bash
cd /mnt/d/slam/zkyd_mola
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j$(nproc)
ctest --test-dir build --output-on-failure
```
Expected: 19 个测试全部 PASS。

- [ ] **Step 7: 提交**

```bash
git add slam_core slam_tests config
git commit -m "feat: Engine 引擎（YAML 装配/时间戳排序/故障隔离）+ 演示模块 + 示例配置"
```

---

### Task 12: 合成数据端到端测试（Phase 1 验收）

**Files:**
- Create: `slam_tests/test_e2e.cpp`
- Modify: `slam_tests/CMakeLists.txt`

**Interfaces:**
- Consumes: Engine + `config/demo_synthetic.yaml`（Task 11）
- Produces: 闭环 SLAM 正确性验收：回环后末帧误差 < 0.3m 且显著小于纯里程计误差（> 0.5m）；至少 1 条 LOOP 约束被后端接收

- [ ] **Step 1: 写失败测试**

创建 `slam_tests/test_e2e.cpp`：
```cpp
#include <gtest/gtest.h>
#include "slam_core/engine.hpp"

using namespace zkyd;

TEST(E2E, LoopClosureCorrectsDrift) {
  Engine engine;
  ASSERT_TRUE(engine.loadConfig(std::string(ZKYD_SOURCE_DIR) + "config/demo_synthetic.yaml"));
  engine.start();

  const int total = 4 * 25 + 20;  // 4 边 × 25 步 + 20 重访帧
  for (int i = 0; i < total; ++i) engine.feedSensor(SensorData{});
  engine.stop();

  // 纯里程计末帧误差（真值终点 = 起点 (0,0,0)）
  const auto& raw = engine.rawTrajectory();
  ASSERT_FALSE(raw.poses.empty());
  double raw_err = raw.poses.back().t.norm();

  // 优化后末帧误差
  const auto& opt = engine.optimizedTrajectory();
  ASSERT_FALSE(opt.poses.empty());
  double opt_err = opt.poses.back().t.norm();

  EXPECT_GT(raw_err, 0.5);          // 无回环时漂移明显
  EXPECT_LT(opt_err, 0.3);          // 回环后收敛
  EXPECT_GT(engine.loopCount(), 0u);  // 回环约束确实产生并被后端接收
}
```

- [ ] **Step 2: 运行确认失败**

在 `slam_tests/CMakeLists.txt` 加 `test_e2e.cpp` 后构建：
```bash
cd /mnt/d/slam/zkyd_mola
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j$(nproc) 2>&1 | tail -5
```
Expected: `fatal error: slam_core/engine.hpp` 不应再出现——此时应因缺少 `test_e2e.cpp` 中引用的 API 而失败；若一切就绪则运行：
```bash
ctest --test-dir build -R E2E --output-on-failure
```
Expected: FAIL 或编译错误（说明测试尚未实现对应行为）；实现齐备后见 Step 3。

- [ ] **Step 3: 修正行为使测试通过**

若失败原因为：raw_err 不足 0.5（噪声太小）→ 调大 `config/demo_synthetic.yaml` 中 `odom_noise_std`（如 0.12）；若 opt_err 不收敛 → 检查 `min_ts_gap`/`score_threshold` 导致回环未被检出（用 `loopCount()` 调试）或重访帧点云网格与帧 0 不一致（检查 `DummyOdom::makeCloud` 的网格取整）。若循环约束被 `min_query_interval` 抑制（`query_every_n_=5` 帧 × 0.1s = 0.5s 间隔 < 2.0s）→ 将 `min_query_interval` 调至 0.5 或把 `query_every_n_` 调整为每帧查询。调整后重新构建运行直到：
```bash
cd /mnt/d/slam/zkyd_mola
cmake --build build -j$(nproc)
ctest --test-dir build --output-on-failure
```
Expected: 20 个测试全部 PASS，其中 E2E 三断言全绿。

- [ ] **Step 4: 提交**

```bash
git add slam_tests/test_e2e.cpp slam_tests/CMakeLists.txt config/demo_synthetic.yaml
git commit -m "test: 合成数据端到端（闭环修正漂移 + 回环约束产生）"
```

---

### Task 13: 文档（Phase 1 交付物）

**Files:**
- Create: `README.md`
- Create: `docs/core-architecture.md`
- Modify: `docs/mola-architecture-notes.md`（如有必要补充）

**Interfaces:**
- Consumes: Task 5-12 产物
- Produces: 构建/测试/扩展指南（Phase 2 工程师与后续维护者的唯一入口文档）

- [ ] **Step 1: 写 README**

创建 `README.md`：
```markdown
# zkyd_mola

借鉴 MOLA 核心思想的模块化 SLAM 编排框架（Phase 0-1：核心库骨架）。
架构设计与 MOLA 解剖笔记见 `docs/`。

## 构建与测试（WSL）

```bash
sudo apt install -y libeigen3-dev libyaml-cpp-dev libgtsam-dev
cd /mnt/d/slam/zkyd_mola
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j$(nproc)
ctest --test-dir build --output-on-failure
```

## 目录结构

- `slam_core/` 核心库（纯 C++17，零 ROS 依赖）：datatypes / modules / engine / backends / algo
- `slam_tests/` 单元测试与合成数据端到端测试
- `config/` YAML 装配示例（`demo_synthetic.yaml`）
- `docs/` 架构规格、实现计划、MOLA 解剖笔记

## 即插即用演示

改 `config/demo_synthetic.yaml` 的 `engine:` 段即可整体换模块（如
`relocalization: scancontext_reloc` → 其他实现；`backend: gtsam_backend` → 其他实现）。
```

- [ ] **Step 2: 写核心架构文档**

创建 `docs/core-architecture.md`，结构固定：
```markdown
# slam_core 核心架构

## 数据流
（LMR 主线：适配器/前端 → 引擎时间戳排序 → 后端因子图 → 轨迹 → 全局地图）

## 模块接口一览
（Module / OdometryModule / RelocalizationModule / BackendModule / GlobalMapModule 的
职责与回调约定，签名见 include/slam_core/module.hpp）

## 新增一个算法模块的步骤
1. 继承对应接口（如 OdometryModule），实现 configure/start/stop/name/业务方法
2. 在 Engine::ensureBuiltins 中注册（或外部调用 Engine::registerModule）
3. 在 YAML 的 engine: 段切换模块名并配置 modules: 段
4. 为模块写合成数据单测 + 端到端验证

## 已知简化与后续（Phase 2）
- 回环约束 delta 为身份近似，Phase 2 用 Open3D ICP 精配准替换
- 引擎按帧批量排序，实时性由 Phase 2 桥接层保证
- 传感器乱序超出批量窗口的帧会被丢弃（按时间戳排序策略）
```

- [ ] **Step 3: 提交**

```bash
git add README.md docs/core-architecture.md
git commit -m "docs: README 与核心架构文档（Phase 1 交付）"
```

---

## Phase 1 验收标准（完成条件）

- [ ] `ctest --test-dir build --output-on-failure` 全部通过（约 20 个测试）
- [ ] `slam_core` 无 ROS include、无 PCL 依赖（`grep -rn "rclcpp\|ros/" slam_core/` 为空）
- [ ] `config/demo_synthetic.yaml` 单文件可完整复现闭环 SLAM（合成数据）
- [ ] `docs/mola-architecture-notes.md` 与 `docs/core-architecture.md` 就绪
- [ ] 全部提交历史为 Task 粒度（test:/feat:/docs:）

## 规格覆盖说明（推迟项）

- **原始数据记录器**（规格 §5"数据记录"）：推迟到 Phase 2 与 ROS 桥接层一起实现——记录器需要消费桥接层的传感器话题数据流，Phase 1 无 ROS 层无从记录；Phase 2 直接用 rosbag2 存储（规格已允许"自定义二进制格式或直接 rosbag2"）。
- **Open3D ICP 精配准**（规格 §5 回环"精验证"）：Phase 2 实现；Phase 1 的 ScanContext 约束用身份相对位姿（近似），已在 Task 10/13 标注。
