# Baseline provenance and compatibility fixes

This branch is an audited ROS 2 adaptation of the HKU-MaRS Voxel-SLAM algorithm at upstream commit 70fc8a28d63823d5989ff184daeea0787b672398. It was derived via the third-party ROS 2 port (6b2f97c946047b72e72001e8aa375e413904e4a7), not independently ported from scratch. The pre-review baseline is preserved in Git history at 3fb2fb7c1feca43ac12ad7f9e24ea2b86895ccfb.

## Scope of this revision
- BTC: actual returned nearest-neighbor count, empty cloud/history and plane-list guards, candidate frame index bounds, unused angle field initialization, full SVD for fixed-size 3x3 matrices, invalid projection geometry/bin/index guards and release of temporary merged planes. Normal descriptor bin-count truncation and matching thresholds are retained. Upper distance bound is exclusive; invalid inputs no longer read uninitialized/out-of-bounds data. Empty input retains its frame slot.
- Active voxel-map iterators are compared against the correct container.
- For nonempty sparse maps, cut_voxel_multi, multi_recut and multi_margi use min(configured workers, active voxels), rather than skipping map updates. This changes previously broken sparse-input behavior.
- HBA uses the keyframe state snapshot already taken under its mutex instead of rereading that state outside the lock. This is not a proof of full thread safety.

## Deliberately retained
The official estimator equations, covariance expressions, IMU integration/preintegration and deskew, BA trial/acceptance model, voxel-index convention, pose graph weighting and normal-based degeneracy detection are unchanged by this revision. Known defects/limitations in those paths (gravity BA rollback, rejected-trial voxel cache, IMU endpoint propagation, near-pi log, saturation and map covariance, among others) remain and may affect results. This is not a fully repaired or safety-validated estimator. If an inherited defect prevents valid experiments, document it and apply the minimum needed repair consistently to both comparison algorithms before testing; do not silently exclude failures.

## Port-specific differences already present
The prior baseline contains strict input coverage (at least five new IMU samples per scan, max_imu_gap_s=0.02, max_scan_s=0.11), bounded queues, fault latching, finite input filtering, timestamp sorting, ROS 2 scheduling/QoS, sparse HBA residual handling, thread/session guards, output gating, and revised map I/O. These are not all upstream behaviors. Reliable subscriptions may be incompatible with a best-effort publisher. Check bag QoS and timestamps before replay, do not bypass synchronization faults without investigation. Default MID-360 algorithm parameters are unchanged. The nominal extrinsic is not a calibration for every dataset.

## Comparison protocol
Use the same data and calibration, matching QoS, playback speed, output flags and algorithm settings. Record received/processed scan counts, timing faults, resets, and failures. Compare online trajectories separately from final globally optimized trajectories. Keep upstream ROS 1 reference runs where possible. This branch is an audited, compatibility-repaired upstream-algorithm baseline, not byte-identical official source. Optimized has a different inherited revision; align shared correctness guards (in particular sparse map maintenance) before interpreting a baseline-versus-optimized result as a controlled comparison. Keep the fixed official and pre-review commit IDs for provenance.

## Validation
A standalone C++17 check compiled with g++ and -D_GLIBCXX_DEBUG passed same-container lookup, 25 small workload partitions and 21 returned-neighbor counts. Reproduce from repository root:
`g++ -std=c++17 -D_GLIBCXX_DEBUG -Wall -Wextra tests/test_baseline_guards.cpp -o /tmp/baseline_guards && /tmp/baseline_guards`
These tests cover independent rules, not production ROS/PCL/Eigen functions. Full ROS 2 Humble build, sanitizer checks, official ROS 1 parity, public dataset replay and hardware validation have NOT been performed.

Build in a separate ROS 2 workspace from optimized (same package name), after sourcing ROS Humble and the Livox driver workspace:
`colcon build --symlink-install --packages-select voxel_slam --cmake-args -DCMAKE_BUILD_TYPE=Release`
Then source its install/setup.bash and run `ros2 launch voxel_slam vxlm_mid360.launch.py`. Repeat Debug build and exercise sparse/empty data, BTC loop, initialization, map saving/loading and explicit finish. No claims of speed or accuracy improvements are made.
