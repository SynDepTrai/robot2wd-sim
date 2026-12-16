"""RViz trên laptop (cùng mạng, cùng ROS_DOMAIN_ID với Pi), dùng cấu hình RViz chuẩn của Nav2:
"2D Pose Estimate" (/initialpose), "Nav2 Goal", /scan, map, costmap, robot model.

  ros2 launch robot2wd_bringup rviz.launch.py                     # robot thật
  ros2 launch robot2wd_bringup rviz.launch.py use_sim_time:=true  # mô phỏng
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(get_package_share_directory("nav2_bringup"), "rviz", "nav2_default_view.rviz")
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        Node(package="rviz2", executable="rviz2", name="rviz2", output="screen", arguments=["-d", config],
             parameters=[{"use_sim_time": LaunchConfiguration("use_sim_time")}]),
    ])
