# Voxel-SLAM ROS 2 Optimized

ROS 2 Humble / MID-360. Based on HKU-MaRS 70fc8a2 and the ROS 2 port 6b2f97c.
See [review fixes, isolated build steps, calibration and validation limitations](docs/REVIEW_FIXES.md).
Run ros2 launch voxel_slam vxlm_mid360.launch.py after sourcing the workspace.

The default uses motion initialization, the right-perturbation point covariance and a single deskew per point. The default TF child is imu_link. See the review for explicit calibration, static startup, and tests.

Independent mathematical regression: `python3 tests/test_review_math.py` (NumPy/SciPy; not a complete ROS build).
Explicit pose-only topics: `/slam/pose_map`, `/slam/pose_odom`. See the review document before using compatibility odometry fields or the unoptimized tail export.
