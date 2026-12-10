# Livox multi-generation input support

The core LIO, BA, loop and GIS algorithms do not depend on sensor model.
Input contracts, extrinsics and tuning are separate. This revision is
development code; no complete ROS2 build or real sensor replay was performed.

## Interface modes
- 0: livox_ros_driver2/msg/CustomMsg (SDK2, also normalized older bags).
- 6: sensor_msgs/msg/PointCloud2, explicit time field and format.
- 7: livox_interfaces/msg/CustomMsg (official SDK1 ROS2 driver). Build with
  -DVOXELSLAM_ENABLE_LEGACY_LIVOX=ON after sourcing an independently built
  SDK1 livox_interfaces installation. The default build has no SDK1 dependency.
  Do not install both SDK hardware drivers into the same workspace unless their
  library compatibility has been established.
Old ROS1 livox_ros_driver/CustomMsg and ROS2 aliases can be normalized offline
using scripts/normalize_livox_bag.py; no SDK1 hardware driver is required.
All custom modes use the same native templated parser, integer ns offset
arithmetic and explicit scan overlap checks. Default header/timebase tolerance
1000 ns only accommodates rounding; it does not estimate clock offsets.
Never disable timebase validation to hide clock mismatch.
For mode 6, Sync.pc2_time_field defaults to timestamp and pc2_time_format to
absolute_ns (FLOAT64). Other explicit formats: absolute_s (FLOAT64),
relative_ns (UINT32 or FLOAT64), relative_s (FLOAT32 or FLOAT64).
No timestamp guessing or synthesis. Untimed XYZ/XYZRTL is not supported.
Input reliability may be selected independently for IMU and lidar in Sync
(reliable default; best_effort is opt-in). Reliable replay recommended.

## Sensor profiles
config/avia.yaml is based on the official Voxel-SLAM Avia parameters:
https://github.com/hku-mars/Voxel-SLAM/blob/main/VoxelSLAM/config/avia.yaml
The nominal extrinsic is not a calibration for arbitrary Avia units.
General.blind and blind_m are BOTH metre-valued (the estimator squares once).
Existing numerical blind values are retained. blind_m overrides blind.
The official SDK1 messages are defined at:
https://github.com/Livox-SDK/livox_ros2_driver/tree/master/livox_interfaces/msg
MID-360S, HAP, Avia2 and SDK1 Horizon/Tele/MID units can use matching message
interfaces with verified calibration, IMU and timing; no device-specific
calibration or performance claim is made. External IMU needs measured
extrinsics, time synchronization and validated noise. No fabricated extrinsics.
Use config/sensors/livox_calibration_template.yaml only after replacing all
placeholder values; the invalid rotation intentionally prevents startup.

## Layered launch
ros2 launch voxel_slam vxlm_livox.launch.py config:=/absolute/base.yaml \
  sensor_config:=/absolute/sensor.yaml dataset_config:=/absolute/dataset.yaml \
  algorithm_overlay:=/absolute/algorithm.yaml rviz:=true
Precedence: config, sensor_config, dataset_config, algorithm_overlay.
Later entries override earlier entries. Use absolute paths and inspect
effective parameters via ros2 param dump /voxelslam. Existing launch unchanged.

## Legacy bag normalization (ROS1 or ROS2)
See scripts/normalize_livox_bag.py --help. Install rosbags into a Python 3.10
venv with --system-site-packages (Ubuntu ROS2 Humble) and source ROS2 and
livox_ros_driver2. The native Humble rosbag2_py writer avoids newer metadata
version incompatibility. It copies lidar and IMU only, retaining bag record
timestamps, headers, timebase, offsets, tags and reflectivity. Original bag
and ground truth remain untouched. It does not correct time synchronization,
calibration or acceleration units. Inspect conversion statistics and bag info;
reject incompatible timebase or gaps instead of inventing samples.

## Regression tests
Native tests exercise the production parser (both CustomMsg modes if compiled,
raw scan end, overlap, timestamp mismatch, all six PC2 field/unit combinations,
padded layout and missing time field). Enable with
`-DVOXELSLAM_BUILD_INPUT_TESTS=ON`; run
`ctest --test-dir build/voxel_slam --output-on-failure -R livox_input_test`.
Run the offline validator tests with
`python3 tests/test_normalize_livox_bag.py` (no ROS needed for these tests).
Full serialization and native parser checks still require the target ROS2 setup.
