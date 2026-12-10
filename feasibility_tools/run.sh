#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH ROS_DISTRO
source feasibility_tools/env.sh
case "$2" in
  M0) source feasibility_tmp/builds/baseline/install/local_setup.bash ;;
  M1) source voxel_corrected_ws/install/local_setup.bash ;;
  *) source feasibility_tmp/builds/gis_slam/install/local_setup.bash ;;
esac
livox_bag_env/bin/python feasibility_tools/run.py "$@"
