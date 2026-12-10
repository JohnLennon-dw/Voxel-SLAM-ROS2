#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
root="$PWD"
source /opt/ros/humble/setup.bash
source "$HOME/ws_livox/install/local_setup.bash"
export CMAKE_BUILD_PARALLEL_LEVEL=1 LD_LIBRARY_PATH="$HOME/dynosam_deps/install/lib:${LD_LIBRARY_PATH:-}"
ws="$1"
name="$2"
mkdir -p "feasibility_tmp/builds/$name"
cd "feasibility_tmp/builds/$name"
colcon --log-base log build --base-paths "$root/$ws/src/Voxel-SLAM-ROS2/VoxelSLAM" --executor sequential --packages-select voxel_slam --cmake-args -DCMAKE_BUILD_TYPE=Release -DGTSAM_DIR="$HOME/dynosam_deps/install/lib/cmake/GTSAM"
