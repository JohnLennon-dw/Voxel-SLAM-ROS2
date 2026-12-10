#!/usr/bin/env python3
"""Prepare and run one Voxel-SLAM experiment with its original sensor timestamps."""
import argparse
import fcntl
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys
import traceback

ROOT = Path(__file__).resolve().parents[1]
OUT = Path(os.environ.get("VOXEL_EXPERIMENT_RESULTS",str(ROOT/"e2e_test_results"))).expanduser().resolve()
TEMP = Path(os.environ.get("VOXEL_EXPERIMENT_TEMP",str(ROOT/"e2e_test_tmp"))).expanduser().resolve()
SOURCES = {
    "driving":"driving", "m2td":"m2td_dl_gv_01",
    **{key:f"iilabs/{key}" for key in ("slippage","ramp","loop","elevator","nav_a_diff","nav_a_omni")},
}
VARIANTS = {"M0":"baseline","M1":"corrected",**{key:"gis_slam" for key in ("M1G","D","M2","M3","M4","M2P","M4P","M2L","M4L")}}


def arguments():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dataset",choices=SOURCES,required=True)
    parser.add_argument("--method",choices=VARIANTS,required=True)
    parser.add_argument("--duration",default="30",help="Whole seconds or full")
    parser.add_argument("--rate",default=1.,type=float)
    parser.add_argument("--id",help="Experiment ID, e.g. E01")
    parser.add_argument("--build-provenance",type=Path,default=ROOT/"smoke_test_results/build_provenance.json",help="Explicit verified build record; do not overwrite historical provenance")
    parser.add_argument("--keep-clip",action="store_true",help="Reuse this clip in a subsequent serial case")
    parser.add_argument("--keep-map",action="store_true",help="Retain PCD fragments for diagnosis")
    parser.add_argument("--prepare-only",action="store_true",help="Prepare and audit sensor input")
    parser.add_argument("--ros-domain",default=176,type=int,help="Dedicated ROS2 domain (default 176)")
    args = parser.parse_args()
    if args.duration != "full" and (not args.duration.isdecimal() or int(args.duration)<1):
        parser.error("--duration must be a positive whole number or full")
    if not math.isfinite(args.rate) or args.rate<=0:
        parser.error("--rate must be positive")
    if args.id and (not args.id.isascii() or not args.id.isalnum()):
        parser.error("--id must contain ASCII letters and numbers")
    return args


def env_exec(args, build):
    script = '''
unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH ROS_DISTRO
source "$1/feasibility_tools/env.sh" || exit
unset PYTHONNOUSERSITE
export PYTHONDONTWRITEBYTECODE=1
export ROS_DOMAIN_ID="$2" E2E_ROS_ENV=1
source "$3/install/local_setup.bash" || exit
experiment_root=$1
shift 3
exec "$experiment_root/livox_bag_env/bin/python" "$@"
'''
    os.execvp("bash",["bash","-c",script,"e2e",str(ROOT),str(args.ros_domain),
                      build["build_workspace"],str(Path(__file__).resolve()),*sys.argv[1:]])


def run(args, builds):
    # Load the existing, proven ROS1 converter and the feasibility ROS runner.
    sys.path[:0] = [str(ROOT/"smoke_test_tools"),str(ROOT/"feasibility_tools")]
    import numpy as np
    import prepare
    import run as runner
    from data import dataset, fingerprint, reference_info, calibration, write_json
    from datetime import datetime
    from shutil import disk_usage

    raw_key = SOURCES[args.dataset]
    duration = None if args.duration=="full" else int(args.duration)
    group = OUT/args.dataset
    group.mkdir(parents=True,exist_ok=True)
    for p in (OUT/"build_provenance",OUT/"dataset_profiles"):
        p.mkdir(exist_ok=True)
    prepare.OUT,prepare.TMP = OUT,TEMP
    runner.RESULTS,runner.TEMP = OUT,TEMP
    original = ROOT/"smoke_test_results/dataset_profiles"/f"{raw_key.replace('/','_')}_15s.json"
    fingerprints = json.loads(original.read_text())["source"] if original.exists() else None
    if not (OUT/"disk_before.json").exists():
        write_json(OUT/"disk_before.json",{"available_bytes":disk_usage(ROOT).free})
    clip = prepare.prepare(raw_key,duration,original_files=fingerprints)
    source = dataset(raw_key)
    _,body,_ = calibration(raw_key,source.calibration)
    info = dict(clip,dataset=args.dataset,original_bag=str(source.source),original_files=clip["source"],
        replay_files=clip["clip_files"],replay_topics=list(prepare.TOPICS), imu_messages=clip["imu_count"],
        raw_data_duration_s=clip["record_duration_s"],point_time=clip["point_time"],
        T_imu_from_base_link=body.tolist() if body is not None else None,
        reference=reference_info(source.reference),
        reference_path=str(source.reference) if source.reference else None,
        reference_fingerprint=fingerprint(source.reference) if source.reference else None)
    write_json(group/"dataset_info.json",info)
    np.savetxt(group/"scan_times.csv",np.column_stack([clip["matching_scan_ends_baseline_s"],
                 clip["matching_scan_ends_corrected_s"]]),delimiter=",",fmt="%.9f",
                 header="baseline_end_s,corrected_end_s",comments="")
    if args.prepare_only:
        return
    name = (args.id or datetime.now().strftime("run%Y%m%d%H%M%S"))+"_"+args.method
    case = group/name
    if case.exists():
        raise FileExistsError(f"Existing case directory: {case}")
    try:
        runner.run(args.dataset,args.method,args.rate,name=name,expected_build=builds[VARIANTS[args.method]])
        shutil.copyfile(group/"dataset_info.json",case/"input_profile.json")
    except (Exception, KeyboardInterrupt):
        if case.is_dir():
            (case/"runner_error.txt").write_text(traceback.format_exc())
            if not (case/"acceptance.json").exists():
                write_json(case/"acceptance.json",dict(case=name,status="NOT_VERIFIED",
                    algorithm_status="NOT_VERIFIED",toolchain_status="FAIL",reason="见 runner_error.txt"))
        raise
    post = ["/usr/bin/python3",str(ROOT/"experiment_tools/postprocess.py"),args.dataset,name]
    if args.keep_clip:
        post.append("--keep-views")
    if args.keep_map:
        post.append("--keep-map")
    subprocess.run(post,env=dict(os.environ,PYTHONNOUSERSITE="1"),check=True)
    if not args.keep_clip:
        path = Path(clip["replay_bag"])
        if path.parent == TEMP/"clips":
            shutil.rmtree(path)


def main():
    args = arguments()
    builds = json.loads(args.build_provenance.expanduser().resolve().read_text())
    if os.getenv("E2E_ROS_ENV") != "1":
        env_exec(args,builds[VARIANTS[args.method]])
    TEMP.mkdir(exist_ok=True)
    OUT.mkdir(exist_ok=True)
    with (TEMP/"execution.lock").open("a") as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        run(args,builds)


if __name__ == "__main__":
    main()
