# Review candidate (not ROS-validated)
Base: 1ef6c902b021d614b4a546ece93535d38d15e188.

Preserve marginalized pose files for each new session in session_local_poses.txt before final GBA selection. These are pre-final-GBA, session-gauge poses; never combine disconnected sessions as a global map. Existing alidarState.txt continues to identify the optimized component. No historical loaded map is overwritten by the new archive. Pose write failure is now fatal, and an unused unsafe access to session zero is removed.

The actual ROS2 build, full replay, accepted loop constraints and archive/index correspondence still require local verification.
