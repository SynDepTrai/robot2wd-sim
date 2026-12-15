"""EKF + slam_toolbox (online async). Sim hoặc robot thật đều dùng chung (chỉ khác use_sim_time)."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup = get_package_share_directory("robot2wd_bringup")
    slam_share = get_package_share_directory("slam_toolbox")
    use_sim_time = LaunchConfiguration("use_sim_time")
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        Node(package="robot_localization", executable="ekf_node", name="ekf_filter_node", output="screen",
             parameters=[os.path.join(bringup, "config", "ekf.yaml"), {"use_sim_time": use_sim_time}],
             remappings=[("odometry/filtered", "/odom")]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(slam_share, "launch", "online_async_launch.py")),
            launch_arguments={"slam_params_file": os.path.join(bringup, "config", "slam_toolbox.yaml"),
                              "use_sim_time": use_sim_time, "autostart": "true"}.items()),
    ])
