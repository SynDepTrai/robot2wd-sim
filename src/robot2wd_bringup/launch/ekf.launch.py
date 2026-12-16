"""EKF dung hợp encoder + IMU -> /odom và TF odom->base_footprint (dùng chung cho SLAM và Nav2)."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup = get_package_share_directory("robot2wd_bringup")
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        Node(package="robot_localization", executable="ekf_node", name="ekf_filter_node", output="screen",
             parameters=[os.path.join(bringup, "config", "ekf.yaml"),
                         {"use_sim_time": LaunchConfiguration("use_sim_time")}],
             remappings=[("odometry/filtered", "/odom")]),
    ])
