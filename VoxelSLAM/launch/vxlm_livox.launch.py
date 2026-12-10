"""Layer algorithm, sensor and dataset profiles (later files override earlier ones)."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def nodes(context):
    share = get_package_share_directory("voxel_slam")
    files = []
    for name in ("config", "sensor_config", "dataset_config", "algorithm_overlay"):
        path = LaunchConfiguration(name).perform(context)
        if path:
            path = os.path.abspath(os.path.expanduser(path))
            if not os.path.isfile(path):
                raise RuntimeError(f"{name}: file not found: {path}")
            files.append(path)
    def flag(name):
        v = LaunchConfiguration(name).perform(context).lower()
        if v not in ("true", "false"):
            raise ValueError(f"{name} must be true or false")
        return v == "true"
    clock = {"use_sim_time": flag("use_sim_time")}
    result = [Node(package="voxel_slam", executable="voxelslam", name="voxelslam",
                   parameters=[*files, clock], output="screen")]
    if flag("rviz"):
        result.append(Node(package="rviz2", executable="rviz2",
                           arguments=["-d", os.path.join(share,"rviz_cfg","voxelslam.rviz")],
                           parameters=[clock]))
    return result

def generate_launch_description():
    share = get_package_share_directory("voxel_slam")
    return LaunchDescription([
        DeclareLaunchArgument("config", default_value=os.path.join(share,"config","mid360_original.yaml")),
        DeclareLaunchArgument("sensor_config", default_value=""),
        DeclareLaunchArgument("dataset_config", default_value=""),
        DeclareLaunchArgument("algorithm_overlay", default_value=""),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("rviz", default_value="true"),
        OpaqueFunction(function=nodes),
    ])
