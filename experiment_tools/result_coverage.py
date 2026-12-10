"""Coverage is separate from successful artifact generation."""
def coverage(metrics, mapstats, win_size):
    fragments=int(metrics.get("map_fragment_count",0))
    matched=int(mapstats.get("scan_count",0))
    global_pose=metrics.get("global",{})
    online=metrics.get("online",{})
    gr=global_pose.get("matched_scan_range",[])
    orng=online.get("matched_scan_range",[])
    resets=int(metrics.get("resets",0))
    map_ok=(fragments>0 and matched==fragments and mapstats.get("status")=="reconstructed")
    # Marginalized graph excludes the last sliding window. Do not require
    # its last index to equal the last online index.
    graph_ok=(len(gr)==2 and len(orng)==2 and gr[0]<=orng[0] and
              0<=max(0,orng[1]-gr[1])<=win_size and
              global_pose.get("count")==matched and global_pose.get("unmatched_count")==0 and
              global_pose.get("increasing") is True and
              global_pose.get("finite") is True and
              not any(a<=gr[1] and b>=gr[0] for a,b in
                  global_pose.get("missing_scan_ranges_zero_based_inclusive",[])))
    online_ok=(len(orng)==2 and online.get("finite") is True and
               online.get("increasing") is True and online.get("unmatched_count")==0 and
               not any(a<=orng[1] and b>=orng[0] for a,b in
                   online.get("missing_scan_ranges_zero_based_inclusive",[])))
    runtime_ok=(metrics.get("slam_exit")==0 and metrics.get("bag_exit")==0 and
                not metrics.get("lifecycle_error") and not metrics.get("input_fault_reasons")
                and metrics.get("raw_last_scan_observed") is True
                and metrics.get("global_optimization_completed") is True)
    return dict(saved_fragment_association_ratio=matched/fragments if fragments else None,
                saved_fragment_association="PASS" if map_ok else "FAIL",
                marginalized_trajectory_coverage="PASS" if graph_ok and not resets else "FAIL",
                full_run_integrity="PASS" if map_ok and graph_ok and online_ok and runtime_ok and not resets else "FAIL",
                runtime_completed=runtime_ok, online_internal_coverage="PASS" if online_ok else "FAIL", resets=resets,
                expected_unmarginalized_tail_limit=win_size)
