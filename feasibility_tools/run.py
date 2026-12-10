"""Run one case with isolated ROS prefixes, scan-end evidence and resource sampling."""
import csv
from datetime import datetime
import fcntl
import json
import os
from pathlib import Path
import re
import shutil
import signal
import subprocess
import sys
from time import monotonic
import traceback

import numpy as np
import psutil
import rclpy
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from rosbag2_interfaces.srv import Resume
from nav_msgs.msg import Odometry
from std_msgs.msg import String
import yaml

from data import ROOT, RESULTS, TEMP, GIB, sha, write_json

MODES = {
    "M0": ("baseline", "voxel_validation", "baseline", None),
    "M1": ("corrected", "voxel_corrected_ws", "corrected", None),
    "M1G": ("gis_off", "voxel_gis_ws", "gis_slam", None),
    "D": ("diagnostics", "voxel_gis_ws", "gis_slam", "gis_diagnostics"),
    "M2": ("projection", "voxel_gis_ws", "gis_slam", "gis_projection"),
    "M3": ("refinement", "voxel_gis_ws", "gis_slam", "gis_curvature"),
    "M4": ("combined", "voxel_gis_ws", "gis_slam", "gis_combined"),
    "M2P": ("projection_partial", "voxel_gis_ws", "gis_slam", "gis_projection_partial"),
    "M4P": ("combined_partial", "voxel_gis_ws", "gis_slam", "gis_combined_partial"),
    "M2L": ("projection_legacy_gate", "voxel_gis_ws", "gis_slam", "gis_projection_legacy_gate"),
    "M4L": ("combined_legacy_gate", "voxel_gis_ws", "gis_slam", "gis_combined_legacy_gate"),
}
GIS_DEFAULTS = {
    "diagnostics": False, "project_weak_directions": False,
    "curvature_refinement": False, "keep_tracking_in_degeneracy": False,
    "min_rank_for_tracking": 4, "min_matches": 30,
    "rotation_length_m": 1.0, "relative_eigen_threshold": .01,
    "absolute_eigen_threshold": 1e-6, "radius_m": 0.0,
    "max_sagitta_m": .005, "max_plane_rms_m": .02, "min_refinement_support": 40,
}
EXPECTED = {
    "baseline": "4ad721c64ebf74b64c40138d877eee11a8b7d20c",
    "corrected": "1ef6c902b021d614b4a546ece93535d38d15e188",
    "gis_slam": "0784077477672d6290441baf58db7abb3d28afa0",
}


def now():
    return datetime.now().astimezone().isoformat(timespec="seconds")


def command(args, **kw):
    return subprocess.check_output(args, text=True, **kw).strip()


def load_parameters(file):
    return yaml.safe_load(file.read_text())["/**"]["ros__parameters"]


def setup(key, mode, rate, temporary, output, expected_build=None):
    _, ws, branch_key, overlay = MODES[mode]
    workspace = ROOT / ws
    isolated = TEMP / "builds" / branch_key
    build = Path(expected_build["build_workspace"]) if expected_build else (isolated if branch_key != "corrected" else workspace)
    install = build / "install/voxel_slam"
    binary = install / "lib/voxel_slam/voxelslam"
    repo = workspace / "src/Voxel-SLAM-ROS2"
    git = ["git", "-C", str(repo)]
    commit = command([*git, "rev-parse", "HEAD"])
    expected_commit = expected_build["commit"] if expected_build else EXPECTED[branch_key]
    if commit != expected_commit:
        raise RuntimeError(f"Unexpected source commit: {commit}, expected {expected_commit}")
    prefix = command(["ros2", "pkg", "prefix", "voxel_slam"])
    if Path(prefix) != install:
        raise RuntimeError(f"ROS 2 underlay selected {prefix}, expected {install}")
    links = command(["ldd", str(binary)])
    if "not found" in links:
        raise RuntimeError(f"Missing shared library: {links}")
    state = command([*git, "status", "--porcelain"])
    diff = command([*git, "diff", "HEAD", "--"])
    provenance = RESULTS / "build_provenance" / f"{branch_key}.json"
    patch = None
    if diff:
        patch = provenance.with_suffix(".patch")
        patch.write_text(diff+"\n")
    if expected_build and (sha(binary) != expected_build["binary_sha256"]
                           or diff.strip() != (expected_build.get("source_patch") or "").strip()):
        raise RuntimeError("Binary or tracked source diff differs from verified stage-one build")
    cmake = (build / "build/voxel_slam/CMakeCache.txt").read_text()
    build_fields = [line for line in cmake.splitlines() if re.match(
        r"^(CMAKE_BUILD_TYPE|CMAKE_(CXX_COMPILER|CXX_FLAGS.*)|BUILD_TESTING|GTSAM_DIR|CMAKE_HOME_DIRECTORY|livox_ros_driver2_DIR|livox_interfaces_DIR|VOXELSLAM_.*):", line)]
    details = {
        "workspace": str(workspace), "build_workspace": str(build), "ros_prefix": prefix,
        "ament_prefix_path": os.environ.get("AMENT_PREFIX_PATH"), "branch": command([*git, "branch", "--show-current"]),
        "commit": commit, "status": state, "patch": str(patch) if patch else None,
        "patch_sha256": sha(patch) if patch else None, "binary": str(binary),
        "binary_sha256": sha(binary), "dependencies_ldd": links.splitlines(),
        "cmake": build_fields, "compiler": command(["/usr/bin/c++", "--version"]).splitlines()[0],
        "CMakeLists_sha256": sha(repo/"VoxelSLAM/CMakeLists.txt"), "package_xml_sha256": sha(repo/"VoxelSLAM/package.xml"),
    }
    write_json(provenance, details)
    info = json.loads((RESULTS / key / "dataset_info.json").read_text())
    for item in info["replay_files"] + info["original_files"]:
        stat = Path(item["path"]).stat()
        if stat.st_size != item["bytes"] or stat.st_mtime_ns != item["mtime_ns"]:
            raise RuntimeError(f"Input fingerprint invalidated: {item['path']}")
    if info["imu_acceleration_unit"] != "g":
        raise RuntimeError("Calibrated IMU acceleration unit is unresolved")
    config_root = repo / "VoxelSLAM/config"
    config_file = config_root / ("mid360_original.yaml" if mode == "M0" else "mid360_pointcloud2.yaml")
    p = load_parameters(config_file)
    tr = np.array(info["T_imu_from_lidar"])
    maps = temporary / "maps"
    maps.mkdir()
    p["General"].update(lidar_type=0 if info.get("replay_lidar_type") == "livox_ros_driver2/msg/CustomMsg" else 6, lid_topic="/livox/lidar", imu_topic="/livox/imu",
                        blind=.5, extrinsic_tran=tr[:3, 3].tolist(),
                        extrinsic_rota=tr[:3, :3].flatten().tolist(),
                        save_path=str(maps)+"/", bagname="session", is_save_map=1)
    p["Output"]["debug"] = False
    if mode != "M0":
        p["General"].update(blind_m=-1.0, accel_unit="g")
        # Match the baseline's recorded-map load. The corrected path topics
        # still publish both odometry streams independently of these settings.
        p["Output"].update(path_map=False, path_odom=False, final_snapshot=False,
                           global_map=False, scan=True, increment=True)
    if branch_key == "gis_slam":
        p["GIS"] = dict(GIS_DEFAULTS)
        if overlay:
            p["GIS"].update(load_parameters(config_root / f"algorithms/{overlay}.yaml")["GIS"])
    effective = output / "effective.yaml"
    effective.write_text(yaml.safe_dump({"/**": {"ros__parameters": p}}, sort_keys=False))
    qos = output / "qos.yaml"
    qos.write_text(yaml.safe_dump(dict.fromkeys(info["replay_topics"],
        {"reliability": "reliable", "durability": "volatile", "history": "keep_last", "depth": 400})))
    node_args = ["stdbuf", "-oL", "-eL", str(binary), "--ros-args",
                 "--params-file", str(effective)]
    bag_args = ["ros2", "bag", "play", info["replay_bag"], "--topics", *info["replay_topics"],
                "--qos-profile-overrides-path", str(qos), "--rate", str(rate), "--start-paused",
                "--disable-keyboard-controls", "--wait-for-all-acked", "5000"]
    manifest = {
        "experiment": output.name, "case": mode, "dataset": key, "method": MODES[mode][0], "dataset_path": info["original_bag"],
        "data_format": info["source_format"], "input_fingerprints": info["original_files"],
        "replay_fingerprints": info["replay_files"],
        "input_clip_requested_s": info.get("requested_duration_s"),
        "clip_record_ns": [info.get("clip_rx_first_ns"), info.get("clip_rx_last_ns")],
        "input_lidar_count": info["lidar_frames"], "input_imu_count": info["imu_messages"],
        "input_topics": info["replay_topics"], "input_lidar_type": info.get("replay_lidar_type"),
        "node_command": node_args, "bag_command": bag_args,
        "finish_service": "/voxelslam/set_parameters: finish=true",
        "effective_config": effective.name, "effective_config_sha256": sha(effective),
        "qos_sha256": sha(qos), "source_config": str(config_file), "source_config_sha256": sha(config_file),
        "T_imu_from_lidar": info["T_imu_from_lidar"], "imu_accel_unit": info["imu_acceleration_unit"],
        "pc2_time": info["point_time"], "rate": rate, "domain": os.environ["ROS_DOMAIN_ID"],
        "rviz": False, "capture": ["/Odometry", "/slam/status"] + ([] if mode == "M0" else ["/Odometry_Corrected"]),
        "started": now(), "disk_free_before_bytes": shutil.disk_usage(ROOT).free,
        "build": details, "temporary_map_path": str(maps),
    }
    write_json(output / "manifest.json", manifest)
    return info, manifest, node_args, bag_args


def close(process):
    if process is None or process.poll() is not None:
        return
    for sig, wait_s in ((signal.SIGINT, 8), (signal.SIGTERM, 4), (signal.SIGKILL, 2)):
        os.killpg(process.pid, sig)
        try:
            process.wait(wait_s)
            return
        except subprocess.TimeoutExpired:
            pass


class Capture:
    def __init__(self, node, output, mode, ends, target):
        self.node = node
        self.ends = ends
        self.target = target
        self.tail_seen = False
        self.online = []
        self.corrected = []
        self.transitions = []
        self.reset_observations = []
        self.frames = {}
        self.first = monotonic()
        self.subs = [
            node.create_subscription(Odometry, "/Odometry", lambda m:self.pose(m, self.online), 100),
            node.create_subscription(String, "/slam/status", self.status,
                QoSProfile(depth=40, durability=DurabilityPolicy.TRANSIENT_LOCAL)),
        ]
        if mode != "M0":
            self.subs.append(node.create_subscription(Odometry, "/Odometry_Corrected",
                lambda m:self.pose(m, self.corrected), 100))
        self.output = output

    def pose(self, msg, rows):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        stamp = msg.header.stamp
        text = f"{stamp.sec}.{stamp.nanosec:09d}"
        rows.append((text, p.x, p.y, p.z, q.x, q.y, q.z, q.w, monotonic()-self.first))
        key = "online" if rows is self.online else "map_online"
        self.frames[key] = [msg.header.frame_id, msg.child_frame_id]
        if (rows is self.online and abs(float(text)-self.ends[self.target])<5e-6
                and np.isfinite(rows[-1][1:8]).all()
                and abs(np.linalg.norm(rows[-1][4:8])-1)<1e-3):
            self.tail_seen = True

    def status(self, msg):
        if msg.data=="reset":
            self.reset_observations.append({
                "wall_elapsed_s":monotonic()-self.first,
                "online_pose_index_after_reset":len(self.online),
                "map_online_pose_index_after_reset":len(self.corrected),
                "last_observed_online_stamp":self.online[-1][0] if self.online else None,
            })
        if not self.transitions or self.transitions[-1][1] != msg.data:
            self.transitions.append((monotonic()-self.first, msg.data))

    def dump(self):
        if self.reset_observations:
            write_json(self.output/"observed_resets.json",self.reset_observations)
        for file, rows in (("trajectory_online.tum", self.online),
                           ("trajectory_map_online.tum", self.corrected)):
            if rows:
                with (self.output / file).open("w") as out:
                    csv.writer(out, delimiter=" ", lineterminator="\n").writerows(row[:8] for row in rows)
        if self.transitions:
            with (self.output / "slam_status.csv").open("w") as out:
                w = csv.writer(out)
                w.writerow(["elapsed_s", "status"])
                w.writerows(self.transitions)


def telemetry(output, log):
    deg = [line.split()[1:] for line in log.splitlines() if line.startswith("GIS_DATA ")]
    vox = [line.split()[1:] for line in log.splitlines() if line.startswith("VOXEL_DATA ")]
    trace = []
    for line in log.splitlines():
        if "mean/p95/p99/max" in line:
            stamp = re.search(r"\[([\d.]+)\]", line)
            for name, values in re.findall(r"([a-z_]+)=([\d.]+/[\d.]+/[\d.]+/[\d.]+)", line):
                trace.append((stamp[1] if stamp else "", name, *values.split("/")))
    for filename, columns, rows in (
        ("degeneracy.csv", "stamp_s rank valid matches degraded projected_weak_iterations invalid_projection_iterations lambda1 lambda2 lambda3 lambda4 lambda5 lambda6 weak_rx weak_ry weak_rz weak_tx weak_ty weak_tz", deg),
        ("voxel_statistics.csv", "stamp_s local_root_voxels cumulative_rms_splits cumulative_sagitta_splits cumulative_depth_limits cumulative_support_limits", vox),
        ("timing.csv", "wall_stamp_s stage rolling_mean rolling_p95 rolling_p99 rolling_max", trace),
    ):
        if rows:
            with (output / filename).open("w") as file:
                w = csv.writer(file)
                w.writerow(columns.split())
                w.writerows(rows)
    timing = {r[1]: dict(zip(("mean","p95","p99","max"), map(float,r[2:]))) for r in trace}
    return {
        "spectrum_records": len(deg) if deg else None,
        "rank_histogram": {str(rank): sum(int(row[1]) == rank and int(row[2]) for row in deg) for rank in range(7)} if deg else None,
        "invalid_spectra": sum(not int(row[2]) for row in deg) if deg else None,
        "weak_projection_scans": sum(int(row[5]) > 0 for row in deg) if deg else None,
        "weak_projection_iterations": sum(int(row[5]) for row in deg) if deg else None,
        "projection_invalid_iterations": sum(int(row[6]) for row in deg) if deg else None,
        "rms_splits": int(vox[-1][2]) if vox else None,
        "sagitta_splits": int(vox[-1][3]) if vox else None,
        "rolling_timing_final_ms": timing,
    }


def pose_info(rows, ends):
    if not rows:
        return {"count": 0}
    poses = np.asarray([row[:8] for row in rows], dtype=float)
    t = poses[:, 0]
    idx = np.clip(np.searchsorted(ends, t), 1, len(ends)-1)
    idx = np.where(np.abs(ends[idx]-t) < np.abs(ends[idx-1]-t), idx, idx-1)
    valid = abs(ends[idx]-t) < 5e-6
    matched = idx[valid]
    missing = np.setdiff1d(np.arange(len(ends)), matched)
    gaps = np.split(missing, np.flatnonzero(np.diff(missing) != 1)+1)
    xyz = poses[:, 1:4]
    finite = bool(np.isfinite(poses).all())
    return {
        "count": len(poses), "finite": finite, "increasing": bool((np.diff(t)>0).all()),
        "matched_scan_count": len(set(matched)), "unmatched_count": int((~valid).sum()),
        "matched_scan_range": [int(matched.min()), int(matched.max())] if len(matched) else [],
        "missing_scan_ranges_zero_based_inclusive": [[int(row[0]),int(row[-1])] for row in gaps if len(row)],
        "length_m": float(np.linalg.norm(np.diff(xyz,axis=0),axis=1).sum()) if finite else None,
        "start_end_m": float(np.linalg.norm(xyz[-1]-xyz[0])) if finite else None,
        "max_quaternion_norm_error": float(np.max(np.abs(np.linalg.norm(poses[:,4:8],axis=1)-1))) if finite else None,
        "first_stamp": rows[0][0], "last_stamp": rows[-1][0],
    }


def run(key, mode, rate, *, name=None, expected_build=None):
    name = name or f"{mode}_{MODES[mode][0]}"
    output = RESULTS / key / name
    temporary = TEMP / "maps" / key / name
    output.mkdir(parents=True, exist_ok=False)
    temporary.mkdir(parents=True, exist_ok=False)
    info, manifest, node_args, bag_args = setup(key, mode, rate, temporary, output, expected_build)
    ends = np.loadtxt(output.parent / "scan_times.csv", delimiter=",", skiprows=1)[:, -2 if mode == "M0" else -1]
    uncovered = info["unbracketed_baseline_scans" if mode == "M0" else "unbracketed_corrected_scans"]
    target = max(set(range(len(ends)))-set(uncovered))
    if shutil.disk_usage(TEMP).free - max(GIB, len(ends)*100_000) < 10 * GIB:
        raise RuntimeError("预计运行产生地图分片后可用空间低于 10 GiB")
    playback = slam = None
    slam_exit = bag_exit = None
    finish_sent = finished = False
    reason = None
    start = monotonic()
    resumed = replay_end = None
    cpu_rss = []
    highwater = 0
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("feasibility_capture")
    capture = Capture(node, output, mode, ends, target)
    resume = node.create_client(Resume, "/rosbag2_player/resume")
    finish = node.create_client(SetParameters, "/voxelslam/set_parameters")
    env = dict(os.environ, ROS_LOG_DIR=str(temporary/"ros_logs"))
    log_file = temporary/"slam.log"
    play_file = temporary/"replay.log"
    last_sample = 0

    def spin():
        nonlocal last_sample, highwater
        rclpy.spin_once(node, timeout_sec=.03)
        tick = monotonic()
        if slam and slam.poll() is None and tick-last_sample >= .25:
            try:
                proc = psutil.Process(slam.pid)
                rss = proc.memory_info().rss
                cpu = proc.cpu_times()
                with (Path("/proc") / str(slam.pid) / "status").open() as status:
                    peak = next(int(line.split()[1])*1024 for line in status if line.startswith("VmHWM:"))
                highwater = max(highwater, peak)
                cpu_rss.append((tick-start, cpu.user+cpu.system, rss, peak))
            except (OSError, psutil.Error, StopIteration):
                pass
            last_sample = tick

    def wait_for(predicate, timeout, failure):
        until = monotonic()+timeout
        while not predicate():
            if monotonic() >= until:
                raise RuntimeError(failure)
            if slam and slam.poll() is not None:
                raise RuntimeError(f"SLAM exited unexpectedly ({slam.returncode})")
            spin()

    def interrupt(_signum, _frame):
        raise KeyboardInterrupt("Interrupted by operator")
    old_sigterm = signal.signal(signal.SIGTERM, interrupt)
    with log_file.open("w") as slam_log, play_file.open("w") as replay_log:
        try:
            slam = subprocess.Popen(node_args, stdout=slam_log, stderr=subprocess.STDOUT,
                                    env=env, start_new_session=True)
            topics = info["replay_topics"]
            wait_for(lambda: finish.service_is_ready() and
                all(any(e.node_name=="voxelslam" for e in node.get_subscriptions_info_by_topic(t))
                    for t in topics), 20, "SLAM subscriptions or finish service did not appear")
            playback = subprocess.Popen(bag_args, stdout=replay_log, stderr=subprocess.STDOUT,
                                        env=env, start_new_session=True)
            wait_for(lambda: resume.service_is_ready() and
                all(any(e.node_name=="rosbag2_player" for e in node.get_publishers_info_by_topic(t))
                    for t in topics), 30, "Paused bag publishers or resume service did not appear")
            graph = {}
            for t in topics:
                graph[t] = {"publishers": [f"{e.node_name}:{e.topic_type}:{e.qos_profile.reliability.name}" for e in node.get_publishers_info_by_topic(t)],
                            "subscribers": [f"{e.node_name}:{e.topic_type}:{e.qos_profile.reliability.name}" for e in node.get_subscriptions_info_by_topic(t)]}
            write_json(output/"ros_connections.json", graph)
            future = resume.call_async(Resume.Request())
            wait_for(future.done, 10, "Bag resume service timed out")
            future.result()
            resumed = monotonic()
            wait_for(lambda: playback.poll() is not None or
                     any(status.startswith("fault:") for _, status in capture.transitions),
                     info["raw_data_duration_s"]/rate+60, "Bag playback timed out")
            if playback.poll() is None:
                raise RuntimeError("Latched input fault during playback: " +
                                   next(s for _,s in capture.transitions if s.startswith("fault:")))
            replay_end = monotonic()
            bag_exit = playback.returncode
            if bag_exit:
                raise RuntimeError(f"Bag player exit code {bag_exit}")
            wait_for(lambda: capture.tail_seen or any(s.startswith("fault:") for _,s in capture.transitions),
                     20, f"No odometry evidence for last usable scan {target} at {ends[target]:.9f}")
            if not capture.tail_seen or any(s.startswith("fault:") for _,s in capture.transitions):
                raise RuntimeError("Final usable scan was unverified or input fault latched")
            request = SetParameters.Request(parameters=[Parameter(name="finish", value=ParameterValue(
                type=ParameterType.PARAMETER_BOOL, bool_value=True))])
            finish_sent = True
            future = finish.call_async(request)
            wait_for(future.done, 10, "Finish service timed out")
            finished = bool(future.result().results[0].successful)
            if not finished:
                raise RuntimeError("SLAM rejected final optimization request")
            stop_at = monotonic()+300
            while slam.poll() is None and monotonic()<stop_at:
                spin()
            if slam.poll() is None:
                raise RuntimeError("SLAM did not exit within GBA deadline")
            slam_exit = slam.returncode
            for _ in range(10):
                spin()
        except (Exception, KeyboardInterrupt) as exc:
            reason = str(exc) or type(exc).__name__
            (output/"error_summary.txt").write_text(traceback.format_exc())
        finally:
            close(playback)
            close(slam)
            if playback and bag_exit is None:
                bag_exit = playback.returncode
            if slam and slam_exit is None:
                slam_exit = slam.returncode
            capture.dump()
            node.destroy_node()
            rclpy.shutdown()
    signal.signal(signal.SIGTERM, old_sigterm)
    with (output/"resource_usage.csv").open("w") as file:
        w = csv.writer(file)
        w.writerow(("elapsed_s", "slam_cpu_s", "slam_rss_bytes", "slam_vm_hwm_bytes"))
        w.writerows(cpu_rss)
    log = log_file.read_text(errors="replace")
    play_log = play_file.read_text(errors="replace")
    final = []
    pose_files = sorted((temporary/"maps").glob("*/alidarState.txt"))
    sessions = []
    fragment_count = sum(1 for _ in (temporary/"maps").glob("*/*.pcd"))
    for poses in pose_files:
        rows = [line.split()[:8] for line in poses.read_text().splitlines() if line.strip()]
        if rows and all(len(row)==8 for row in rows):
            sessions.append(dict(name=poses.parent.name, poses=len(rows),
                                 start=rows[0][0], end=rows[-1][0]))
            if len(pose_files) == 1:
                final.extend(rows)
            else:
                (output/f"trajectory_global_{poses.parent.name}.tum").write_text(
                    "".join(" ".join(row)+"\n" for row in rows))
    if final:
        (output/"trajectory_global.tum").write_text("".join(" ".join(row)+"\n" for row in final))
    # Preserve disconnected session poses without treating them as global GBA.
    local_sessions = []
    for poses in sorted((temporary/"maps").glob("*/session_local_poses.txt")):
        rows = [line.split()[:8] for line in poses.read_text().splitlines() if line.strip()]
        if rows and all(len(row)==8 for row in rows):
            dest = f"trajectory_session_local_{poses.parent.name}.tum"
            (output/dest).write_text("".join(" ".join(row)+"\n" for row in rows))
            local_sessions.append(dict(name=poses.parent.name, file=dest, poses=len(rows),
                pcds=sum(1 for _ in poses.parent.glob("*.pcd")), start=rows[0][0],end=rows[-1][0],
                pose_kind="pre-final-GBA; independent session gauge unless connected"))
    perf = telemetry(output, log)
    elapsed = monotonic()-start
    resources = np.array(cpu_rss).reshape(-1,4)
    cpu = np.diff(resources[:,1]) / np.diff(resources[:,0])*100 if len(resources)>1 else []
    faults = list(dict.fromkeys(re.findall(r"Input stopped \(([^)]+)\)",log) +
                  [s.split(":")[1] for _, s in capture.transitions if s.startswith("fault:")]))
    gba = [float(t) for t in re.findall(r"GBA opt: ([\d.]+)s", log)]
    initial = next((seconds for seconds,status in capture.transitions if status=="initialized"), None)
    accepted_edges = list((temporary/"maps").glob("edge.txt"))
    metrics = {
        "dataset":key,"method":mode,"input_lidar":len(ends),"input_imu":info["imu_messages"],
        "pose_frames":capture.frames,"online":pose_info(capture.online,ends),
        "map_online":pose_info(capture.corrected,ends),"global":pose_info(final,ends),"global_sessions":len(sessions),"global_session_ranges":sessions,"map_fragment_count":fragment_count,
        "local_session_archives":local_sessions,
        "initialized":initial is not None or bool(capture.online),
        "degraded_transitions":sum(s=="degraded" for _,s in capture.transitions),
        "init_since_capture_start_s":initial,
        "init_since_replay_s":max(0,initial + capture.first-resumed) if initial is not None and resumed else None,"init_solver_s":[float(t) for t in re.findall(r"init time: ([\d.]+)",log)],
        "resets":len(re.findall(r"\bReset\b",log)), "input_fault_reasons":faults, "input_fault_types":len(faults),
        "lifecycle_error":reason, "bag_exit":bag_exit,"slam_exit":slam_exit,
        "last_usable_scan_index_zero_based":target,"last_usable_scan_end_s":ends[target],"last_usable_scan_observed":capture.tail_seen,
        "raw_last_scan_observed":capture.tail_seen and target==len(ends)-1,
        "missing_boundary_scan_indices":uncovered,
        "finish_request_sent": finish_sent, "finish_parameter_succeeded":finished,
        "global_optimization_started":bool(re.search(r"gba_flag enter:|GBAsize:|GBA opt:",log)),
        "global_optimization_completed":bool(gba) and slam_exit==0,
        "final_pose_file_saved":bool(sessions), "map_fragments_saved":fragment_count>0,
        "global_optimization_skip_no_data":bool(re.search(r"^no data$",log,re.M)),
        "gba_s":gba,"bag_s":replay_end-resumed if replay_end and resumed else None,
        "wall_s":elapsed,"mean_cpu_percent_one_core":float(np.mean(cpu)) if len(cpu) else None,
        "peak_cpu_percent_one_core":float(np.max(cpu)) if len(cpu) else None,
        "mean_slam_rss_bytes":float(resources[:,2].mean()) if len(resources) else None,
        "peak_slam_rss_bytes":highwater or None,
        "online_output_hz":((len(capture.online)-1)/(capture.online[-1][-1]-capture.online[0][-1])) if len(capture.online)>1 else None,
        "loop_btc_positive_candidates":len(re.findall(r"^Find Loop",log,re.M)),
        "loop_addedge_logs":len(re.findall(r"^addedge:",log,re.M)), "loop_map_updates":len(re.findall(r"^loop update:",log,re.M)),
        "loop_edge_file_records":sum(sum(bool(line.strip()) for line in p.read_text().splitlines()) for p in accepted_edges) if accepted_edges else None,
        "bag_underflow_warnings":len(re.findall(r"queue is starved",play_log,re.I)),
        **perf,
    }
    metrics["loop_candidate_scores"] = [float(x) for x in re.findall(r"^score: ([\d.]+)",log,re.M)]
    if reason or faults or slam_exit!=0 or bag_exit!=0:
        status = "PARTIAL" if capture.tail_seen and metrics["initialized"] and not faults and bag_exit==0 and not gba else "FAIL"
    elif not gba or not final or not metrics["online"].get("finite") or not metrics["global"].get("finite"):
        status = "PARTIAL"
    elif metrics["resets"] or target != len(ends)-1 or (mode in {"M2","M4","M2P","M4P","M2L","M4L"} and not perf["weak_projection_scans"]) or (
            mode in {"M3","M4","M4P","M4L"} and not (perf["rms_splits"] or perf["sagitta_splits"])):
        status = "PARTIAL"
    elif (metrics["online"].get("unmatched_count") or not metrics["online"].get("increasing")
          or not metrics["global"].get("increasing")
          or any(a > metrics["online"]["matched_scan_range"][0] and b < target
                 for a,b in metrics["online"]["missing_scan_ranges_zero_based_inclusive"])):
        status = "PARTIAL"
    else:
        status = "PASS"
    write_json(output/"metrics.json", metrics)
    write_json(output/"acceptance.json", {"status":"PARTIAL" if status=="PASS" else status,
        "runtime_status":status,"map_visualization":"pending","case":mode,"reason":reason})
    manifest.update(ended=now(),disk_free_after_bytes=shutil.disk_usage(TEMP).free)
    write_json(output/"manifest.json",manifest)
    # Preserve per-scan tracking gate evidence separately from high-volume logs.
    gate_lines=[line for line in log.splitlines() if line.startswith("GIS_TRACK ")]
    if gate_lines:
        (output/"tracking_gate.txt").write_text("\n".join(gate_lines)+"\n")
    relevant = [line for line in log.splitlines() if re.search(
        r"Input stopped|^Reset|\bReset\b|Exception|\[ERROR\]|Find Loop|^score:|addedge:|loop update:|gba_flag enter|GBA opt:|init time:|no data|GBAsize|I/O|failure",line)]
    (output/"runtime_evidence.txt").write_text("\n".join(
        [*log.splitlines()[:20], *relevant[:80], *relevant[80:][-40:], "", *play_log.splitlines()[-25:]])+"\n")
    print(now(), key, mode, status, metrics["online"]["count"], metrics["global"]["count"], reason, flush=True)


if __name__ == "__main__":
    TEMP.mkdir(exist_ok=True)
    with (TEMP/"run.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        run(sys.argv[1],sys.argv[2], float(sys.argv[3]) if len(sys.argv)>3 else 1.0)
