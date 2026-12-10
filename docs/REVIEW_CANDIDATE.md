# Review candidate (not ROS-validated)
Base: aa283a77c0f8e91bc5766eb513c8a498aa2e8145.

Preserve marginalized pose files for each new session in session_local_poses.txt before final GBA selection. These are pre-final-GBA, session-gauge poses; never combine disconnected sessions as a global map. Existing alidarState.txt continues to identify the optimized component. No historical loaded map is overwritten by the new archive. Pose write failure is now fatal, and an unused unsafe access to session zero is removed.

Strict overlays remain unchanged. The new partial overlays are experimental bounded grace policies: rank/matches and a valid spectrum are necessary, not sufficient for reliable tracking. The 20-scan budget is a diagnostic choice, not a theoretically derived threshold; the original degradation counter still applies after the grace expires. GIS_TRACK records the gate and counter. No changes to the projection, covariance, Local BA or GBA factors. Test with the same 30 s Driving / 15 s M2TD clips; compare M1G, D, M2, M3, M4 and partial variants. Run c++ -std=c++17 tests/test_gis_tracking.cpp -o /tmp/test_gis_tracking && /tmp/test_gis_tracking.\n
The actual ROS2 build, full replay, accepted loop constraints and archive/index correspondence still require local verification.

Additional diagnostic controls preserve the original normal-eigenvalue gate (>=14) while retaining projected-information updates and requiring valid, nonempty spectrum and sufficient matches. These are not the unmodified baseline gate and are not a recommended final tracking policy. They isolate the impact of replacing the normal gate with a rank-six gate more closely than the bounded grace policy alone.
