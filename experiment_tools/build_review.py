#!/usr/bin/env python3
"""Build one candidate without replacing historical binaries or provenance."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import tempfile

ROOT=Path(__file__).resolve().parents[1]
WORKSPACES={"baseline":"voxel_validation","corrected":"voxel_corrected_ws","gis_slam":"voxel_gis_ws"}

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("key",choices=WORKSPACES)
    p.add_argument("--commit",required=True,help="Exact expected HEAD SHA")
    p.add_argument("--provenance",type=Path,default=ROOT/"review_build_provenance.json")
    args=p.parse_args()
    workspace=ROOT/WORKSPACES[args.key]
    repo=workspace/"src/Voxel-SLAM-ROS2"
    def git(*cmd):
        return subprocess.check_output(["git","-C",str(repo),*cmd],text=True).strip()
    def verify():
        if git("rev-parse","HEAD")!=args.commit or git("diff","HEAD","--"):
            raise RuntimeError("Expected exact commit and clean tracked source")
        if git("ls-files","--others","--exclude-standard","--","VoxelSLAM"):
            raise RuntimeError("Untracked files under build package; inspect before building")
    verify()
    provenance=args.provenance.expanduser().resolve()
    seed=ROOT/"smoke_test_results/build_provenance.json"
    records=json.loads((provenance if provenance.exists() else seed).read_text())
    build_root=ROOT/"review_builds"
    build_root.mkdir(exist_ok=True)
    build=Path(tempfile.mkdtemp(prefix=args.key+"-",dir=build_root))
    script=r'''
set -eo pipefail
unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH ROS_DISTRO
source /opt/ros/humble/setup.bash
source "$HOME/ws_livox/install/local_setup.bash"
export CMAKE_BUILD_PARALLEL_LEVEL=1 LD_LIBRARY_PATH="$HOME/dynosam_deps/install/lib:${LD_LIBRARY_PATH:-}"
cd "$1"
colcon --log-base log build --base-paths "$2/VoxelSLAM" --executor sequential --packages-select voxel_slam --cmake-args -DCMAKE_BUILD_TYPE=Release -DGTSAM_DIR="$HOME/dynosam_deps/install/lib/cmake/GTSAM" -DVOXELSLAM_BUILD_INPUT_TESTS=ON -DVOXELSLAM_ENABLE_LEGACY_LIVOX=OFF
'''
    with (build/"build.log").open("w") as log:
        subprocess.run(["bash","-c",script,"build-review",str(build),str(repo)],stdout=log,stderr=subprocess.STDOUT,check=True)
    verify()
    binary=build/"install/voxel_slam/lib/voxel_slam/voxelslam"
    if not binary.is_file():
        raise RuntimeError("Expected executable missing")
    records[args.key]=dict(workspace=str(workspace),build_workspace=str(build),branch=git("branch","--show-current"),
                          commit=args.commit,source_patch="",binary=str(binary),
                          binary_sha256=hashlib.sha256(binary.read_bytes()).hexdigest())
    provenance.parent.mkdir(parents=True,exist_ok=True)
    tmp=provenance.with_suffix(".tmp")
    tmp.write_text(json.dumps(records,indent=2)+"\n")
    tmp.replace(provenance)
    print("Verified candidate build:",binary,"\nProvenance:",provenance)

if __name__=="__main__":
    main()
