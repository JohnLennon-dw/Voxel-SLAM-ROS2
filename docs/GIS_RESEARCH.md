# GIS experimental development branch

Derived from corrected 790ede44e9f73aa83968767fe6b01126c16d9507. The baseline remains unchanged. All experimental
modules are off by default in the existing profiles. The new GIS profiles are
for PointCloud2 absolute-ns bags, not a calibrated GIS deployment.

- gis_diagnostics.yaml: 6x6 measurement information spectrum only.
- gis_projection.yaml: additionally discard weak measurement-information modes.
- gis_curvature.yaml: only additional local voxel refinement.
- gis_combined.yaml: both experimental changes.
The GIS profiles use the same legacy geometric and noise parameters as the
corrected PC2 profile. Set General.blind_m, Odometry.down_size, voxel size,
rotation_length_m, radius_m and extrinsics from measured data before a GIS trial.
Radius 0 means no nominal radius prior, only RMS-triggered extra refinement.
The threshold defaults are hypotheses, not tuned/validated settings.

For a right rotation increment and world translation define
z=[L*delta_theta, delta_t], delta_x=D*z, D=diag(1/L,1/L,1/L,1,1,1).
Use Hn=D^T H D, bn=D^T b and eigenvalues of Hn/N for thresholding.
Projection keeps the same eigenmodes of Hn and bn, transforming both back to the
original coordinates before the existing joint state solve; the IMU prior is
unchanged. This is an approximate local measurement model, not proof of
full-state observability or filter consistency. It cannot recover an unobserved
axis or eliminate drift. Initialization still uses inherited criteria, and
local/global BA do not apply the projection. keep_tracking_in_degeneracy is
disabled by default: opt-in with projection and adequate rank/matches only.
Status remains degraded in partial tracking. Never control from it without
independent state/robot safety verification.

Curve refinement: only additional subdivision of otherwise planar local
octree nodes with support and remaining depth. Uses sqrt(lambda_min) and,
optionally, nominal cylinder radius plus voxel diagonal as conservative chord
proxy; not estimated curvature, not a guarantee on every voxel or BA plane.
No global BA refinement changes. Actual depth/support caps and map saturation
limitations remain. Compare against a simple small-voxel baseline.

Build and run in a separate workspace; no ROS/PCL/Eigen/GTSAM build or replay
has been executed remotely. Production-header check (on machine with Eigen):
g++ -std=c++17 -O2 -I/usr/include/eigen3 tests/test_gis_geometry.cpp -o /tmp/gis_geometry && /tmp/gis_geometry

Validate on synthetic cylinders with known poses, then existing driving bag,
reference trajectory and real GIS data. Record rank, directions, matches,
resets, CPU/RSS, latency, trajectory and map error. Use identical calibration,
playback and output settings for all variants. Do not label these research
features as accuracy improvements before measurement.

## Executed development checks

The three files gis_geometry.hpp (40f8730), frame_math.hpp (29dafcf)
and tests/test_gis_geometry.cpp (175a833) were copied byte-for-byte
and checked against their Git blob hashes, then compiled with g++ C++17
and the locally available Eigen headers. The executable printed
"GIS and covariance checks passed". No assertions failed.

Independent NumPy/SciPy check: 1,512 ideal cylindrical wall points (radius
0.5 m, axial span 2 m), unit-weight point-plane Jacobians, L=1 m. Per-point
information eigenvalues approximately [0, 4.57e-18, 0.1833333, 0.1833333,
0.5, 0.5], numerical rank 4. Right-perturbation point Jacobian central
finite difference (step 1e-6) maximum absolute difference 8.31e-11.

These are geometry/helper tests only. Production parser, estimator,
ROS2 integration, memory/latency and full-data replay remain untested.
