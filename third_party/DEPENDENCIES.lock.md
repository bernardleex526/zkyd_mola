# Phase C ROS 2 SLAM dependency lock

The setup script checks out these exact commits under
`/home/bernardx526/zkyd_mola_ws/src/vendor`. Tags are recorded for human
readability, but checkout verification always compares the full commit SHA.

| Dependency | Upstream | Requested revision | Actual checkout | License | Purpose |
| --- | --- | --- | --- | --- | --- |
| FAST_LIO_ROS2 | `https://github.com/Ericsii/FAST_LIO_ROS2.git` | `2fffc570a25d0df172720bac034fbdb6a13d2162` | `2fffc570a25d0df172720bac034fbdb6a13d2162` | GPL-2.0-only | External ROS 2 LiDAR-inertial odometry process |
| Livox-SDK2 | `https://github.com/Livox-SDK/Livox-SDK2.git` | tag `v1.3.1` | `f5d9375f84efe2b15bc0a052d3e18482ed13adf4` | MIT with bundled third-party notices | Reproducible MID-360/MID-360S transport SDK for the Livox driver |
| livox_ros_driver2 | `https://github.com/Livox-SDK/livox_ros_driver2.git` | tag `1.1.3` | `4f40ab789d7305207a3b371f635b114068b68601` | MIT with bundled third-party notices | ROS 2 `CustomMsg` and IMU input for FAST-LIO2 |

The upstream projects remain separate processes/packages and are not copied
into this repository. FAST_LIO_ROS2 receives the repository-owned
`third_party/patches/FAST_LIO_ROS2-lidar-timestamp-jitter.patch` compatibility
patch during workspace setup. It only changes the vendor callback's handling
of sub-20 ms timestamp jitter; larger time regressions retain the upstream
buffer-reset behavior. Livox-SDK2 is installed into the WSL workspace-local
prefix `vendor_install/livox_sdk2`; `/usr/local` is not used as the
reproducibility source.

## Four-layer runtime additions (2026-08-19)

- ROS 2 Humble navigation2 / nav2_bringup (Ubuntu Jammy binary packages)
- PyYAML (Ubuntu python3-yaml)
- pytest (Ubuntu python3-pytest)
- Provider V2 remains repository-local; no new vendored algorithm source was added.


The ordered FAST-LIO patch set also includes
`third_party/patches/FAST_LIO_ROS2-odometry-covariance.patch`: publish the current
IKFoM covariance before sending odometry, preserve position/rotation ordering,
and rotate SO(3) body-tangent covariance and cross terms into fixed odom axes.
