# Dependency boundaries

The modular core has two optional heavy algorithm dependencies. Both are
enabled by default in the root CMake build:

```bash
cmake -S . -B build \
  -DZKYD_ENABLE_GTSAM=ON \
  -DZKYD_ENABLE_OPEN3D=ON
```

`ZKYD_ENABLE_GTSAM=OFF` skips only `backend_gtsam` and its GTSAM-specific
tests. `ZKYD_ENABLE_OPEN3D=OFF` skips only `registration_open3d`. Core data
contracts, `slam_engine`, Scan Context, voxel map, occupancy projection, and
all tests unrelated to the disabled plugin remain enabled.

## Ownership

| Dependency | Owning package | Permitted use |
| --- | --- | --- |
| Eigen | `slam_core_api` | Contract math types and validation |
| GTSAM | `backend_gtsam` | Pose-graph conversion and optimization only |
| Open3D | `registration_open3d` | Point-cloud conversion and GICP only |
| pluginlib / class_loader | ROS plugin packages and `slam_plugin_loader` | Discovery, construction, export |
| ROS 2 | `slam_ros/*` and ROS adapter packages | Nodes, messages, parameters, TF |

`slam_core_api` and `slam_engine` must not include ROS, pluginlib, Open3D,
GTSAM, or PCL headers. Algorithm conversion helpers stay private to the
package that owns the corresponding dependency.

## Acceptance

Run the three-variant clean build and compile-command audit in WSL:

```bash
bash /mnt/d/slam/zkyd_mola/scripts/ci/test_dependency_isolation.sh
```

The script builds with all dependencies, without GTSAM, and without Open3D.
It runs the applicable tests for every variant, checks that disabled shared
libraries were not produced, and rejects forbidden include paths or compile
flags on every `slam_core_api` compilation unit. Skip messages are explicit
and name the controlling option.
