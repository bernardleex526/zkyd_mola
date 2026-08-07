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

> 说明：依赖已装时可跳过 apt（Phase 1 全程未使用 sudo 安装）。
> GTSAM 4.2.0 的 CMake target 为裸名 `gtsam`（非 `GTSAM::gtsam`）。
> googletest 经 FetchContent 从 GitHub 下载（约 3MB），首次 configure 需网络；
> 本环境走代理（http_proxy=127.0.0.1:7890），新环境网络受限时 configure 可能失败。

## 目录结构

- `slam_core/` 核心库（纯 C++17，零 ROS 依赖）：datatypes / modules / engine / backends / algo（概念分组；实际为扁平 `include/slam_core/*.hpp` + `src/*.cpp`）
- `slam_tests/` 单元测试与合成数据端到端测试（20 个：2 smoke + 4 datatypes + 3 modules + 1 gtsam + 4 scancontext + 2 reloc + 3 engine + 1 e2e）
- `config/` YAML 装配示例（`demo_synthetic.yaml`）
- `docs/` 架构规格、实现计划、MOLA 解剖笔记

## 即插即用演示

改 `config/demo_synthetic.yaml` 的 `engine:` 段即可整体换模块（如
`relocalization: scancontext_reloc` → 其他实现；`backend: gtsam_backend` → 其他实现）。
模块的私有配置放在 `modules:` 段，按模块名索引。

合成数据闭环演示（E2E 验收口径）：

```bash
ctest --test-dir build -R E2E --output-on-failure
# 纯里程计末帧漂移 > 0.5m → 回环后 < 0.3m；loopCount > 0
```

## 已知限制（Phase 1）

- 回环约束相对位姿为身份近似（ScanContext 只做粗检索），精配准留待 Phase 2（Open3D ICP）
- 引擎按到达序同步处理（非实时）；实时性与传感器桥接由 Phase 2 ROS 层保证
