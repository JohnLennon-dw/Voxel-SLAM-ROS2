# Optimized branch: correctness and reliability review

Review base: ecea13bbaaca8b75c197f2a719ed823d72e1aff6. Main and baseline were not modified. The default LiDAR geometry, noise and voxel parameters were preserved. This is a development branch, not a validated deployment release.

## Changes
- LM: gravity trials start from the accepted state; restore voxel sufficient statistics after a rejected final trial or solve failure; reject invalid gain ratios and non-identifiable plane-normal derivatives.
- BTC: sparse nearest-neighbor handling, fixed-size full SVD, empty clouds/history and bounds checks, projection-bin checks, deterministic legacy angle field, temporary plane ownership.
- Geometry: stable SO(3) logarithm via Eigen AngleAxis, initialized state members, floor-based voxel indexing across local/global maps and BTC.
- LiDAR measurement covariance: algebraically equivalent isotropic angular-noise form, no mutation of measured point coordinates; invalid rays excluded. The equivalence assumes equal tangent angular variances, not arbitrary anisotropic noise.
- IMU: interpolate both endpoints, retain physical right-bracket sample for subsequent scans, propagate nominal state and covariance across the same clipped interval, feed the same samples into preintegration and stationary initialization. Reverse initialization integration inverts the forward nominal discretization. Existing approximate noise discretization is unchanged.
- Gravity alignment: rotate covariance under the conditional assumption of a fixed world-coordinate change; uncertainty of the estimated alignment itself is not modeled.
- Loop/global: LDLT and finite-value checks, locked keyframe-state snapshot, no cumulative duplicate insertion of recent keyframe points; explicit GBA.thread_num (default 5).
- Input: Sync.stream_timeout_s (default 1.0 s) reports timeout:imu or timeout:lidar using monotonic wall time. Timeout is diagnostic, not synthetic motion or automatic restart. Existing gap/overflow fault latches still apply. Bag pauses can produce diagnostics.
- Map persistence: check read/write return values, parse records and validate graph indices/weights; worker exceptions log and terminate with failure status. On explicit finish, with map saving enabled, unmarginalized_tail contains local PCDs and pre-final-PGO tail_poses.txt, separate from the optimized graph. Do not merge this tail into the final graph without transforming and validating it.
- Navigation: /slam/pose_odom and /slam/pose_map are explicit geometry_msgs/PoseStamped interfaces. Existing /Odometry and /Odometry_Corrected are compatibility pose-only outputs; their default twist/covariances are NOT physical estimates. Local BA and resets may still cause odometry jumps. Watch /slam/status and message timestamps, and do not control from stale or faulted estimates.

## Unresolved model/validation issues
1. Saturated fixed voxels after loop rebuilding still need a complete covariance reconstruction. Keyframes and historical PCDs discard cross covariance and sometimes all point covariance; cov_add is not fully reconciled after pose updates/marginalization. Existing invalid-plane rejection is retained. No invented measurement uncertainty, no removal of saturation cap, no claim that this root issue is solved.
2. BA-to-filter feedback of velocity/bias and posterior covariance, observation/ prior correlation, full pose-graph relative covariance and IMU noise calibration remain theoretical/architectural tasks. Existing graph-weight approximation is checked for legality, not replaced by a marginal covariance.
3. Six-DOF degeneracy analysis, direction-aware map insertion and GIS-specific constraints are future algorithm work; the current normal-matrix test is unchanged. Full IMU interpolation still assumes linear sensor samples and the original approximate error dynamics; deskewed point uncertainty is not a complete trajectory covariance.
4. The snapshot fix does not prove the program race-free. Full ThreadSanitizer/AddressSanitizer and BTC sparse/empty input regression tests remain necessary.
5. Tail export is not a final optimized map or pose graph. No crash-safe/atomic map persistence guarantee.
6. Complete ROS 2 Humble / Eigen / PCL / GTSAM build and MID-360 / Jetson replay are outstanding. No runtime performance or accuracy claims are made.

## Validation
Independent Python mathematical checks were executed with NumPy/SciPy: 10,000 random nonzero rays (maximum relative formula error 1.69e-16, minimum eigenvalue 2.204e-08); 1,000 forward/inverse IMU steps (maximum absolute error 4.441e-16); linear endpoint interpolation integral 0.063525000 vs analytic 0.063525000 on a 0.021 s interval; covariance congruence and negative voxel boundaries passed. These check the equations, not the production C++ functions.
Run from the repository root: `python3 tests/test_review_math.py`.
The environment had g++ but not the complete Eigen/PCL/GTSAM/ROS toolchain, and direct git clone was unavailable; remote files and diffs were inspected using the GitHub connection. No full compilation or sensor execution was performed.

## Target-environment checks
Build this branch in an isolated ROS 2 workspace (same package name as baseline). Source ROS Humble and the livox_ros_driver2 workspace, then run `colcon build --symlink-install --packages-select voxel_slam --cmake-args -DCMAKE_BUILD_TYPE=Release`, source install/setup.bash, and launch `ros2 launch voxel_slam vxlm_mid360.launch.py`. Repeat in Debug with Eigen assertions. Verify actual MID-360 timestamps, acceleration units, measured extrinsics and scan timing; run recorded indoor data before GIS. Exercise static/motion initialization, near-pi rotations, sparse BTC, accepted/rejected LM, loop rebuild, saved maps, explicit finish, sensor interruptions and session resets. Record per-frame latency, memory, CPU, matching/degeneracy and reset counts on Jetson.
