# Public Avia covariance and loop robustness checkpoint

Date: 2026-09-09. Base commit: 022356c4943e80fe0ba08e632c4e2da325b635b7.
This checkpoint is not full-system acceptance.

## Changes and reproduced failures

- FAST-LIO publishes the current covariance before publishing the message, retains position/rotation indices, and rotates its right-body attitude error into ROS fixed odometry axes. Both pinned upstream patches remain required.
- Relative odometry uncertainty is propagated to the right tangent of the measured relative pose. Cross-time covariance is unavailable; independent endpoints are an approximation, not a calibrated noise model. Zero covariance uses an identity covariance fallback; the 1e-9 eigenvalue floor is numerical regularization.
- Open3D target-frame left information is transformed with the SE(3) adjoint into the right tangent used by GTSAM. Conversion failures retain their structured error.
- The submap initial guess previously discarded roll/pitch when applying ScanContext yaw. A 6-DoF regression test reproduced a 1.259 rad orientation error. Heading replacement now preserves odometry tilt.
- A synthetic consistent 1 m chain was pulled to 2.818 m by one false loop. GTSAM loop factors now use block Cauchy loss on the whitened 6-D residual; odometry and prior factors remain Gaussian. `plugins.backend.params.loop_robust_scale` defaults to 1.0 and must be positive and finite. This is a robust influence parameter in whitened units, not sensor noise calibration. Robust loss can suppress genuine large corrections too; the existing drifted-circle positive test still passes.
- Coordinate frame mismatch is rejected before relative uncertainty is computed; preflight failure occurs before inserting a keyframe.

## Evidence

Public source: https://github.com/hku-mars/FAST_LIO#41-livox-avia-rosbag
File: 2020-09-16-quick-shack.bag; SHA-256 05a56e75898f952766f136d1e5db64a35d202e990e3b1052558369d8384d7ffe.
491 lidar messages, 9953 IMU messages. ROS2 clocked conversion and provenance remain under `/var/tmp/codex-slam-audit-20260908/public-data`.
Fixed upstream Avia calibration: IMU<-lidar translation [0.04165,0.02326,-0.0284], playback rate 0.5.

| Experiment | Raw / optimized path (m) | Result |
|---|---|---|
| bag-avia-full-covariance-v1 | 6.812 / 24.817 | Failed endpoint heuristic; no robust loss or tilt preservation |
| bag-avia-preserve-tilt-v1 | 6.814 / 9.260 | Existing checker passed, but deformation remained |
| bag-avia-robust-loops-v1 | 6.743 / 6.726 | Checker passed; robust-loop experiment |
| bag-avia-reviewed-v1 | 6.826 / 6.808 | Complete reviewed working tree, checker and external launch exit 0 |

Replay scheduling changes keyframe sampling; these are not strictly deterministic paired trials.
The final replay has 141 keyframes, 73 accepted geometric loops, 92612 reported map points, 15848 occupied cells, and maximum observed TF age 290 ms. The saved map count may differ from the latest runtime counter because saving uses a completed consistent revision.
Final raw/optimized endpoint distances are 0.0865 / 0.0699 m. They are not absolute errors.

Current regression: standalone CTest 85/85; colcon 288 tests, 0 errors, 0 failures, 1 skipped. The skip remains a vendor source-discovery portability gap. Direct upstream covariance helper compilation and execution passed.
Reports, external execution exits, trajectory and source hashes are alongside this note. Full maps and process logs remain under the named experiment directories in `/var/tmp/codex-slam-audit-20260908`.

## Limits and remaining acceptance

No ground truth is provided by this bag, so ATE/RPE accuracy has not been established. Path agreement alone cannot establish geometric correctness or validate every loop. The saved occupancy comparison shows less gross deformation, but wall thickness, coverage, degeneracy and confidence calibration still need a predeclared quantitative evaluation. The checker retains its historical `endpoint_error` field names; read them as endpoint distances only.
The complete localization/Nav2/Supervisor/Gazebo chain, robot/algorithm matrix, HBA refinement, long-run performance, and clean dependency build remain separate work items from the handoff.
