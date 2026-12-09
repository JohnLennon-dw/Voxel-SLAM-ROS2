"""Run one isolated voxel_slam installation. Driver and bag player are external."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory("voxel_slam")
    clock = {"use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)}
    return LaunchDescription([
        DeclareLaunchArgument("config", default_value=os.path.join(share, "config", "mid360_original.yaml")),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("rviz", default_value="false"),
        Node(package="voxel_slam", executable="voxelslam", name="voxelslam",
             parameters=[LaunchConfiguration("config"), clock], output="screen"),
        Node(package="rviz2", executable="rviz2", arguments=["-d", os.path.join(share, "rviz_cfg", "voxelslam.rviz")],
             parameters=[clock], condition=IfCondition(LaunchConfiguration("rviz"))),
    ])
