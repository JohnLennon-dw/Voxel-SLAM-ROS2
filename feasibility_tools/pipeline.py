"""Resume the requested sequence-by-sequence feasibility matrix."""
from contextlib import contextmanager
import fcntl
import json
from pathlib import Path
import shutil
import subprocess
import sys
from time import sleep
import traceback

from data import ROOT, RESULTS, TEMP, prepare, write_json, dataset, GIB
from run import MODES, now
from render import render, reconstruct

CASES = {
    "driving": ("M0","M1","M1G","D","M2","M3","M4"),
    "m2td_dl_gv_01": ("M0","M1","M2","M3","M4"),
    "iilabs/slippage": ("M0","M1","M2","M3","M4"),
    **{f"iilabs/{name}": ("M0","M1","M4","M2","M3")
       for name in ("ramp","loop","elevator","nav_a_diff","nav_a_omni")},
}


def run_folder(key, mode):
    return RESULTS/key/f"{mode}_{MODES[mode][0]}"


def update(phase, key=None, mode=None, **extra):
    details = dict(time=now(),phase=phase,dataset=key,mode=mode,
                   free_bytes=shutil.disk_usage(ROOT).free,**extra)
    write_json(RESULTS/"progress.json",details)
    print(json.dumps(details,ensure_ascii=False),flush=True)
    subprocess.run([sys.executable,str(ROOT/"feasibility_tools/report.py")],check=False)


@contextmanager
def wait_existing_run():
    with (TEMP/"run.lock").open("a") as lock:
        fcntl.flock(lock,fcntl.LOCK_EX)
        yield


def reject(key, mode, status, reason):
    case = run_folder(key,mode)
    case.mkdir(parents=True,exist_ok=True)
    write_json(case/"acceptance.json",{"case":mode,"status":status,"reason":reason,"map_visualization":"unavailable"})


def build_checks():
    p = RESULTS/"build_provenance"
    ws = ROOT/"voxel_validation/src/Voxel-SLAM-ROS2"
    for name,key in (("baseline_clean_build.log","baseline_build.log"),("gis_clean_build.log","gis_build.log")):
        shutil.copyfile(TEMP/name,p/key)
    compiler = ["c++","-std=c++17","-D_GLIBCXX_DEBUG","-Wall","-Wextra",
                str(ws/"tests/test_baseline_guards.cpp"),"-o",str(TEMP/"baseline_guards")]
    with (p/"baseline_guards_test.log").open("w") as log:
        code = subprocess.run(compiler,stdout=log,stderr=log).returncode
        if not code:
            code = subprocess.run([str(TEMP/"baseline_guards")],stdout=log,stderr=log).returncode
        log.write(f"exit={code}\n")
    # Enable the opt-in parser test target in the independently-built GIS workspace.
    gis = TEMP/"builds/gis_slam/build/voxel_slam"
    source = ROOT/"voxel_gis_ws/src/Voxel-SLAM-ROS2/VoxelSLAM"
    with (p/"gis_fresh_input_test.log").open("w") as log:
        cmd = ["cmake","-S",str(source),"-B",str(gis),"-DVOXELSLAM_BUILD_INPUT_TESTS=ON"]
        for command in (cmd,["cmake","--build",str(gis),"--target","livox_input_test","-j","1"],
                        ["ctest","--test-dir",str(gis),"--output-on-failure","--no-tests=error","-R","^livox_input_test$"]):
            code = subprocess.run(command,stdout=log,stderr=log).returncode
            if code:
                log.write(f"exit={code}\n")
                break
        else:
            log.write("exit=0\n")
    with (p/"gis_patched_geometry_test.log").open("w") as log:
        exe = TEMP/"test_gis_geometry_patched"
        code = subprocess.run(["c++","-std=c++17","-O2","-I/usr/include/eigen3",
            str(source.parent/"tests/test_gis_geometry.cpp"),"-o",str(exe)],stdout=log,stderr=log).returncode
        if not code:
            code = subprocess.run([str(exe)],stdout=log,stderr=log).returncode
        log.write(f"exit={code}\n")


def finish_case(key,mode):
    case = run_folder(key,mode)
    if not (case/"metrics.json").exists():
        return
    name = case.name
    temporary = TEMP/"maps"/key/name
    try:
        reconstruct(key,name)
        render(key)
    except Exception:
        reason = traceback.format_exc()
        (case/"visualization_error.txt").write_text(reason)
        print(reason,flush=True)
        return
    status_file = case/"acceptance.json"
    status = json.loads(status_file.read_text())
    maps = temporary/"maps"
    if status["map_visualization"] == "complete" and maps.exists():
        shutil.rmtree(maps)
    elif (case/"trajectory_global.tum").exists() is False:
        status["map_visualization"] = "unavailable"
        write_json(status_file,status)
        if maps.exists():
            shutil.rmtree(maps)
    for log in ("slam.log","replay.log","ros_logs"):
        path = temporary/log
        if path.is_dir():
            shutil.rmtree(path)
        elif path.exists():
            path.unlink()


def pipeline():
    start = RESULTS/"experiment_start.json"
    if not start.exists():
        current = shutil.disk_usage(ROOT).free
        current += sum(p.stat().st_size for p in (TEMP/"maps").rglob("*.pcd"))
        write_json(start,{"started":now(),"disk_available_bytes":current})
    with wait_existing_run():
        update("build_checks")
        build_checks()
    for key,modes in CASES.items():
        cases = [run_folder(key,mode) for mode in modes]
        if (RESULTS/key/"sequence_complete.json").exists():
            continue
        update("input_check",key)
        try:
            prepare(key)
        except Exception as exc:
            (RESULTS/key).mkdir(parents=True,exist_ok=True)
            (RESULTS/key/"input_error.txt").write_text(traceback.format_exc())
            for mode,case in zip(modes,cases):
                if not (case/"acceptance.json").exists():
                    reject(key,mode,"BLOCKED",str(exc))
            update("input_blocked",key,error=str(exc))
            bag = TEMP/"converted_bags"/key.split("/")[-1]
            # The isolated conversion root was created by this experiment.
            if bag.exists() and not (RESULTS/key/"dataset_info.json").exists():
                shutil.rmtree(bag)
            continue

        for mode,case in zip(modes,cases):
            if not (case/"acceptance.json").exists():
                if case.exists():
                    # Retain artifacts of any interrupted attempt. A directory
                    # created by a still-running case is handled by run.lock above.
                    evidence = case.with_name(case.name+".interrupted-"+now().replace(":",""))
                    case.rename(evidence)
                    old_maps = TEMP/"maps"/key/case.name
                    if old_maps.exists():
                        old_maps.rename(old_maps.with_name(evidence.name))
                update("replaying",key,mode)
                result = subprocess.run(["bash",str(ROOT/"feasibility_tools/run.sh"),key,mode])
                if result.returncode:
                    reject(key,mode,"BLOCKED",f"Runner setup exit {result.returncode}")
            update("accepting",key,mode)
            if (case/"metrics.json").exists():
                finish_case(key,mode)
                metrics = json.loads((case/"metrics.json").read_text())
                evidence = (case/"acceptance.json").read_text()
                print(f"{key} {mode}: online={metrics['online']['count']} final={metrics['global']['count']} {evidence}",flush=True)
            update("case_recorded",key,mode)
        for case in cases:
            temp_case = TEMP/"maps"/key/case.name
            view = temp_case/"render_points.npz"
            if view.exists():
                view.unlink()
        if key != "driving":
            info = json.loads((RESULTS/key/"dataset_info.json").read_text())
            replay = Path(info["replay_bag"])
            if replay.parent == TEMP/"converted_bags" and replay.exists():
                shutil.rmtree(replay)
        write_json(RESULTS/key/"sequence_complete.json",{"ended":now(),"disk_free_bytes":shutil.disk_usage(ROOT).free})
        update("sequence_recorded",key)
    update("complete")


if __name__ == "__main__":
    with (TEMP/"pipeline.lock").open("a") as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        pipeline()
