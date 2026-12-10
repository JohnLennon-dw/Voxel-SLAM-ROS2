#!/usr/bin/env bash
source /opt/ros/humble/setup.bash
source "$HOME/ws_livox/install/local_setup.bash"
export LD_LIBRARY_PATH="$HOME/dynosam_deps/install/lib:${LD_LIBRARY_PATH:-}"
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=173 TZ=Asia/Shanghai
export PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MPLBACKEND=Agg
ulimit -c 0
