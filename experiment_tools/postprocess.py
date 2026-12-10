"""Validate retained outputs before deleting case-owned map fragments."""
import argparse
import csv
import json
import os
from pathlib import Path
import shutil
import sys
import traceback

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/"feasibility_tools"))
from data import write_json
import render
from PIL import Image
from evaluation import evaluate_case, read_tum, self_test
from result_coverage import coverage

OUT=Path(os.environ.get("VOXEL_EXPERIMENT_RESULTS",str(ROOT/"e2e_test_results"))).expanduser().resolve()
TEMP=Path(os.environ.get("VOXEL_EXPERIMENT_TEMP",str(ROOT/"e2e_test_tmp"))).expanduser().resolve()


def read(file):
    return json.loads(file.read_text()) if file.exists() else {}


def valid_tum(folder, name):
    path=folder/f"trajectory_{name}.tum"
    if not path.is_file():
        return False
    try:
        return len(read_tum(path))>0
    except ValueError:
        return False


def valid_image(path):
    if not path.is_file():
        return False
    try:
        with Image.open(path) as im:
            im.verify()
        with Image.open(path) as im:
            return im.width>=600 and im.height>=400 and im.convert("L").getextrema()[0]<im.convert("L").getextrema()[1]
    except (OSError, SyntaxError):
        return False


def segment_reset_stream(case, metrics):
    if not metrics["resets"]:
        return
    import numpy as np

    events_file=case/"observed_resets.json"
    events=json.loads(events_file.read_text()) if events_file.is_file() else []
    result={}
    for kind in ("online","map_online"):
        file=case/f"trajectory_{kind}.tum"
        if not file.is_file():
            continue
        lines=file.read_text().splitlines()
        poses=read_tum(file)
        if events and len(events)==metrics["resets"]:
            cuts=[event[f"{kind}_pose_index_after_reset"] for event in events]
            basis="Pose subscriber counts when the reset status was received"
        else:
            cuts=(np.flatnonzero(np.diff(poses[:,0])>.5)+1).tolist()
            basis="Inferred from continuous playback pose timestamp gaps greater than 0.5 s; compare recorded reset and reinitialization transitions"
        boundaries=sorted({0,len(poses),*(c for c in cuts if 0<c<len(poses))})
        pieces=[]
        (case/"segments").mkdir(exist_ok=True)
        for i,(a,b) in enumerate(zip(boundaries,boundaries[1:]),1):
            part=case/"segments"/f"trajectory_{kind}_{i:02}.tum"
            part.write_text("\n".join(lines[a:b])+"\n")
            pieces.append(dict(file=str(part.relative_to(case)),start_index=a,end_index=b-1,
                start_timestamp=lines[a].split()[0],end_timestamp=lines[b-1].split()[0],
                poses=b-a,length_m=float(np.linalg.norm(np.diff(poses[a:b,1:4],axis=0),axis=1).sum())))
        result[file.name]=dict(raw_stream_may_change_coordinate_frame=True,basis=basis,
                               segments_match_reset_count=len(pieces)==metrics["resets"]+1,pieces=pieces)
        audit=metrics[kind]
        audit.update(length_m=None,start_end_m=None,
                     length_m_segmentwise=sum(p["length_m"] for p in pieces))
    write_json(case/"trajectory_segments.json",result)
    write_json(case/"metrics.json",metrics)


def result(case, info, *, keep_map=False, render_error=None):
    metrics=read(case/"metrics.json")
    if not metrics:
        return
    manifest=read(case/"manifest.json")
    prior=read(case/"acceptance.json")
    runtime_status=prior.get("runtime_status",prior.get("runner_status"))
    mapstats=read(case/"map_statistics.json")
    if mapstats.get("status")=="reconstructed":
        mapstats.update(unmatched_fragments=max(0,metrics["map_fragment_count"]-mapstats["scan_count"]),
                        optimized_session_ranges=metrics["global_session_ranges"])
        write_json(case/"map_statistics.json",mapstats)
    camera_names=("overview","top")
    shots={view:valid_image(case/f"map_{view}.png") and
                 (case.parent/f"camera_{view}.json").is_file() for view in camera_names}
    for view, ok in shots.items():
        if ok:
            shutil.copyfile(case.parent/f"camera_{view}.json",case/f"camera_{view}.json")
    try:
        accuracy=evaluate_case(case,info,metrics)
    except Exception as exc:
        accuracy={"status":"FAIL","reason":str(exc)}
        (case/"evaluation_error.txt").write_text(traceback.format_exc())
    write_json(case/"accuracy.json",accuracy)
    import yaml
    params=yaml.safe_load((case/"effective.yaml").read_text())["/**"]["ros__parameters"]
    integrity=coverage(metrics,mapstats,int(params["LocalBA"]["win_size"]))
    write_json(case/"coverage.json",integrity)
    saved=metrics["global_optimization_completed"]
    method=metrics["method"]
    checks={
        "build_verified":"PASS",
        "input_verified":"PASS",
        "slam_started":"PASS" if (case/"ros_connections.json").exists() else "FAIL",
        "bag_playback_completed":"PASS" if metrics["bag_exit"]==0 else "FAIL",
        "initialization_completed":"PASS" if metrics["initialized"] else "FAIL",
        "online_trajectory_valid":"PASS" if valid_tum(case,"online") else "FAIL",
        "map_online_trajectory_valid":"N/A" if method=="M0" else "PASS" if valid_tum(case,"map_online") else "FAIL",
        "last_scan_confirmed":"PASS" if metrics["last_usable_scan_observed"] else "FAIL",
        "finish_request_accepted":"PASS" if metrics["finish_parameter_succeeded"] else "NOT_VERIFIED",
        "global_optimization_verified":"PASS" if saved else "N/A" if metrics["global_optimization_skip_no_data"] else "FAIL",
        "global_trajectory_valid":"PASS" if valid_tum(case,"global") and saved else "NOT_VERIFIED",
        "global_trajectory_coverage":integrity["marginalized_trajectory_coverage"],
        "map_fragment_coverage":integrity["saved_fragment_association"],
        "full_run_integrity":integrity["full_run_integrity"],
        "slam_normal_exit":"PASS" if metrics.get("slam_exit")==0 and not metrics.get("lifecycle_error") else "FAIL",
        "map_reconstruction_verified":"PASS" if mapstats.get("status")=="reconstructed" and saved else "NOT_VERIFIED",
        "map_overview_verified":"PASS" if shots["overview"] else "NOT_VERIFIED",
        "map_top_verified":"PASS" if shots["top"] else "NOT_VERIFIED",
        "resource_statistics_available":"PASS" if metrics["peak_slam_rss_bytes"] else "NOT_VERIFIED",
        "timing_available":"PASS" if metrics.get("rolling_timing_final_ms") else "PARTIAL" if metrics["gba_s"] else "NOT_VERIFIED",
        "gis_diagnostics":"N/A" if method not in ("D","M2","M3","M4","M2P","M4P","M2L","M4L") else "PASS" if metrics.get("spectrum_records") else "NOT_VERIFIED",
        "gis_refinement":"N/A" if method not in ("M3","M4","M4P","M4L") else "PASS" if metrics.get("rms_splits") or metrics.get("sagitta_splits") else "PARTIAL",
        "gis_weak_projection":"N/A" if method not in ("M2","M4","M2P","M4P","M2L","M4L") else "PASS" if metrics.get("weak_projection_scans") else "NOT_VERIFIED",
        "accuracy_evaluation_verified":accuracy["status"],
    }
    core=("build_verified","input_verified","slam_started","bag_playback_completed","initialization_completed",
          "online_trajectory_valid","map_online_trajectory_valid","last_scan_confirmed","finish_request_accepted",
          "global_optimization_verified","global_trajectory_valid","map_reconstruction_verified","slam_normal_exit",
          "map_overview_verified","map_top_verified","resource_statistics_available")
    all_artifacts=all(checks[k]=="PASS" for k in core if k!="map_online_trajectory_valid") and (
        checks["map_online_trajectory_valid"] in ("PASS","N/A")) and valid_image(case/"trajectory.png")
    collected = all_artifacts and (accuracy["status"] in ("PASS","N/A") or
          info["dataset"]=="m2td" and accuracy["status"]=="NOT_VERIFIED")
    checks["final_artifact_acceptance"]="PASS" if collected and integrity["full_run_integrity"]=="PASS" else "PARTIAL"
    clean=TEMP/"maps"/case.parent.name/case.name
    checks["temporary_cleanup_completed"]="N/A" if keep_map else "NOT_VERIFIED"
    algorithm="PASS"
    if metrics.get("input_fault_reasons") or metrics["bag_exit"]!=0 or metrics.get("slam_exit")!=0 or metrics.get("lifecycle_error") or not metrics["initialized"]:
        algorithm="FAIL"
    elif (metrics["resets"] or metrics.get("degraded_transitions") or
          not metrics["raw_last_scan_observed"] or not saved or checks["online_trajectory_valid"]!="PASS" or
          integrity["full_run_integrity"]!="PASS"):
        algorithm="PARTIAL"
    toolchain="PASS" if collected else "PARTIAL" if metrics["online"]["count"] else "FAIL"
    acceptance=dict(prior,status=algorithm,algorithm_status=algorithm,toolchain_status=toolchain,checks=checks,
                    runner_status=runtime_status, result_integrity=integrity["full_run_integrity"],
                    map_visualization=("complete" if integrity["full_run_integrity"]=="PASS" else "partial") if all(shots.values()) else "unavailable",
                    case=case.name,render_error=render_error)
    evidence={k:metrics[k] for k in (
        "bag_exit","last_usable_scan_observed","finish_request_sent","finish_parameter_succeeded",
        "global_optimization_started","global_optimization_completed","global_optimization_skip_no_data",
        "final_pose_file_saved","map_fragments_saved","slam_exit")}
    acceptance["runtime_evidence"]=evidence
    write_json(case/"acceptance.json",acceptance)
    # Only clean partial maps after every marginalized fragment has a local
    # session pose archive. Otherwise keep for investigation within the budget.
    archives=metrics.get("local_session_archives",[])
    archive_complete=False
    if metrics.get("resets") and archives:
        try:
            archive_report=case/"local_session_map_statistics.json"
            if (clean/"maps").is_dir():
                evidence=render.render_session_archives(case,clean/"maps",archives)
                write_json(archive_report,evidence)
            else:
                evidence=read(archive_report)
            archive_complete=(isinstance(evidence,list) and bool(evidence) and
                              sum(s["pcds"] for s in evidence if s["status"]=="PASS")==metrics["map_fragment_count"] and
                              all(s["status"]=="PASS" and
                                  all(valid_image(case/c["image"]) for c in s["cameras"].values())
                                  for s in evidence) and
                              all(len(read_tum(case/a["file"]))==a["poses"] for a in archives))
        except Exception:
            (case/"session_visualization_error.txt").write_text(traceback.format_exc())
    checks["session_archive_verified"]="PASS" if archive_complete else "PARTIAL" if metrics.get("resets") else "N/A"
    write_json(case/"acceptance.json",acceptance)
    if not keep_map and ((collected and integrity["full_run_integrity"]=="PASS") or archive_complete):
        maps=clean/"maps"
        if maps.exists():
            shutil.rmtree(maps)
        checks["temporary_cleanup_completed"]="PASS"
        write_json(case/"acceptance.json",acceptance)
    for basename in ("ros_logs","slam.log","replay.log"):
        p=clean/basename
        if p.is_dir():
            shutil.rmtree(p)
        elif p.is_file():
            p.unlink()
    metrics["map_reconstruction_wall_s"]=mapstats.get("wall_s")
    metrics["map_points"]=mapstats.get("points")
    metrics["reference_evaluation"]=accuracy["status"]
    write_json(case/"metrics.json",metrics)
    manifest.update(
        reset_segments_file="trajectory_segments.json" if metrics["resets"] else None,
        trajectory_coordinate_frames={
            **metrics["pose_frames"],"global":["map","imu_link"] if metrics["global"]["count"] else None},
        map_reconstruction=mapstats.get("source"),
        shared_camera_files=[f"camera_{k}.json" for k in camera_names if shots[k]],
        reference_evaluation=accuracy["status"],
        final_acceptance=dict(algorithm=algorithm,toolchain=toolchain),
    )
    write_json(case/"manifest.json",manifest)
    loop=metrics.get("loop_edge_file_records")
    summary = [f"# {case.name}","",
        f"算法 {algorithm}，工具链 {toolchain}，结果完整性 {integrity['full_run_integrity']}。",
        f"在线位姿 {metrics['online']['count']}，在线全局修正位姿 {metrics['map_online']['count']}，最终优化位姿 {metrics['global']['count']}。",
        f"最后有效扫描确认 {metrics['last_usable_scan_observed']}，重置 {metrics['resets']} 次，退化状态转换 {metrics.get('degraded_transitions','N/A')} 次。",
        f"GBA {metrics['gba_s']} 秒，回环正候选 {metrics['loop_btc_positive_candidates']}，接受边 {loop if loop is not None else 'N/A'}。",
        f"地图分片 {metrics['map_fragment_count']}，关联分片 {mapstats.get('matched_poses','N/A')}，重建地图点数 {mapstats.get('points','N/A')}。优化会话、起止时间和未优化尾部见 metrics.json。",
        f"参考轨迹评价 {accuracy['status']}，见 accuracy.json。",
    ]
    (case/"result.md").write_text("\n".join(summary)+"\n")


def reference_plot(group,cases):
    from evaluation import convert_body
    import matplotlib.pyplot as plt
    import numpy as np

    info=read(group/"dataset_info.json")
    if not info.get("T_imu_from_base_link") or not info.get("reference_path"):
        return
    ref=read_tum(Path(info["reference_path"]))
    fig,ax=plt.subplots(figsize=(7.5,5.5))
    limits=[]
    try:
        for case in cases:
            a=read(case/"accuracy.json").get("trajectories",{}).get("online",{})
            if a.get("status")!="PASS":
                continue
            rows=read_tum(case/"trajectory_online.tum")
            start,end=a["evaluation_time_range_s"]
            rows=rows[(rows[:,0]>=start)&(rows[:,0]<=end)]
            points=convert_body(rows,np.array(info["T_imu_from_base_link"]))[:,1:4]
            matrix=np.array(a["T_reference_world_from_estimate_world"])
            aligned=points@matrix[:3,:3].T+matrix[:3,3]
            limits.extend((start,end))
            ax.plot(aligned[:,0],aligned[:,1],label=case.name,linewidth=1)
        if limits:
            segment=ref[(ref[:,0]>=min(limits))&(ref[:,0]<=max(limits))]
            for index, part in enumerate(np.split(segment,np.flatnonzero(np.diff(segment[:,0])>.1)+1)):
                if len(part):
                    ax.plot(part[:,1],part[:,2],color="black",linestyle="--",label="OptiTrack" if index==0 else None)
            ax.set(xlabel="x (m)",ylabel="y (m)",aspect="equal",title="Online base_link poses after SE(3) alignment")
            ax.legend()
            fig.tight_layout()
            fig.savefig(group/"comparison/trajectory_reference_comparison.png",dpi=130)
    finally:
        plt.close(fig)


def comparison(group, cases):
    if not cases:
        return
    table=group/"comparison"
    table.mkdir(exist_ok=True)
    rows=[]
    for case in cases:
        m=read(case/"metrics.json")
        a=read(case/"accuracy.json")
        d=read(case/"acceptance.json")
        rows.append(dict(id=case.name,algorithm=d.get("algorithm_status"),toolchain=d.get("toolchain_status"),
                         online=m["online"]["count"],global_poses=m["global"]["count"],
                         map_points=m.get("map_points"),peak_rss_mib=m["peak_slam_rss_bytes"]/2**20 if m["peak_slam_rss_bytes"] else None,
                         gba_s=sum(m["gba_s"]) if m["gba_s"] else None,
                         online_ate_rmse_m=a.get("trajectories",{}).get("online",{}).get("ate_rmse_m")))
    with (table/"metrics_comparison.csv").open("w") as f:
        w=csv.DictWriter(f,fieldnames=rows[0]);w.writeheader();w.writerows(rows)


def process(key, name, *, keep_views=False, keep_map=False):
    group=OUT/key
    case=group/name
    info=read(group/"dataset_info.json")
    manifest=read(case/"manifest.json")
    other_cases=[]
    for path in group.glob("*/manifest.json"):
        old=read(path)
        if old.get("replay_fingerprints")==manifest.get("replay_fingerprints") and old.get("rate")==manifest.get("rate"):
            old_sample=TEMP/"maps"/key/path.parent.name/"render_points.npz"
            if path.parent!=case and old_sample.is_file():
                other_cases.append(path.parent)
    selected=[case,*other_cases]
    for path in selected:
        metrics=read(path/"metrics.json")
        if metrics:
            segment_reset_stream(path,metrics)
    render.RESULTS,render.TEMP=OUT,TEMP
    render_error=None
    try:
        render.reconstruct(key,name)
        render.render(key,selected={p.name for p in selected},evaluate=False,update_acceptance=False)
    except Exception:
        render_error=traceback.format_exc()
        (case/"visualization_error.txt").write_text(render_error)
    for path in selected:
        if path==case or render_error is None:
            retain_map=keep_map if path==case else read(path/"acceptance.json").get("checks",{}).get("temporary_cleanup_completed")=="N/A"
            result(path,info,keep_map=retain_map,render_error=render_error if path==case else None)
    comparison(group,selected)
    reference_plot(group,selected)
    if not keep_views and render_error is None:
        for path in selected:
            sample=TEMP/"maps"/key/path.name/"render_points.npz"
            if sample.is_file():
                sample.unlink()
            if sample.parent.is_dir() and not any(sample.parent.iterdir()):
                sample.parent.rmdir()


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("key",nargs="?")
    parser.add_argument("name",nargs="?")
    parser.add_argument("--keep-views",action="store_true")
    parser.add_argument("--keep-map",action="store_true")
    args=parser.parse_args()
    write_json(OUT/"evaluation_self_test.json",self_test())
    if args.key:
        process(args.key,args.name,keep_views=args.keep_views,keep_map=args.keep_map)
