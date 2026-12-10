# Corrected research branch — not a validated release

Base: optimized 9f12e72c1ccd99fc20b72ee95c6aeb37f791016e; MID-360 PC2 input adapted from validated baseline 4ad721c.
This branch inherits optimized LM rollback, SO(3), IMU endpoint interpolation,
single deskew, explicit accel units, covariance and timing tools; it is not a
controlled one-change comparison with baseline. Do not replace baseline.

Changes: field-offset PC2 parsing (little endian FLOAT64 absolute ns), explicit
overlap tolerance, independent scan end metadata and a single synchronized
frame queue, raw CustomMsg end, configurable blind_m (both blind and blind_m are metres, squared once internally),
full 6x6 pose covariance propagation assuming independent measurement/pose
errors, color by height and 1000s decay. Legacy non-Livox scan-end behavior
retained. The point covariance formula does NOT solve map/prior correlations.
The max-scan and overlap settings require validation on new sensor logs.
The original initialization, saturation and marginalization limitations remain.
No ROS2 compilation or bag execution has been performed for this branch.

Use config/mid360_pointcloud2.yaml for the public absolute-ns bag.
Compile in a separate workspace. Verify full frame processing, endpoint coverage,
no input faults, map/trajectory export and GBA. Compare latency and RSS.

Optional /map_global publishes a bounded single snapshot after final GBA (not a full-resolution export and not including unmarginalized tail). Reliable transient-local publication waits up to 2 s for acknowledgements before shutdown; no guarantee of late subscribers after process exit. PC2 profile enables this output and the navigation Path display. Legacy chunked map disabled in that profile to avoid duplicate publication. Full saved PCD/pose files remain authoritative.

Multi-generation Livox compatibility and corrected blind parameter semantics: see LIVOX_COMPATIBILITY.md.
