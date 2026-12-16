"""Ba EKF song song cho thí nghiệm so sánh: /odom/with_imu (encoder + IMU cùng cho vyaw), /odom/no_imu,
/odom/imu_yaw (vyaw chỉ từ IMU)."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory("robot2wd_bringup"), "config", "ekf_compare.yaml")
    use_sim_time = LaunchConfiguration("use_sim_time")
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        Node(package="robot_localization", executable="ekf_node", name="ekf_with_imu", output="screen",
             parameters=[cfg, {"use_sim_time": use_sim_time}],
             remappings=[("odometry/filtered", "/odom/with_imu")]),
        Node(package="robot_localization", executable="ekf_node", name="ekf_no_imu", output="screen",
             parameters=[cfg, {"use_sim_time": use_sim_time}],
             remappings=[("odometry/filtered", "/odom/no_imu")]),
        Node(package="robot_localization", executable="ekf_node", name="ekf_imu_yaw", output="screen",
             parameters=[cfg, {"use_sim_time": use_sim_time}],
             remappings=[("odometry/filtered", "/odom/imu_yaw")]),
    ])
