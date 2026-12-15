"""EKF + AMCL + Nav2 trên map có sẵn. Bắt buộc: map:=/đường/dẫn/room.yaml"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def _check_map(context):
    path = LaunchConfiguration("map").perform(context)
    if not path:
        raise RuntimeError("Thiếu tham số map:= (đường dẫn file map .yaml, ví dụ map:=maps/room.yaml)")
    if not os.path.isfile(path):
        raise RuntimeError(f"Không tìm thấy file map: {path}")
    return []


def generate_launch_description():
    bringup = get_package_share_directory("robot2wd_bringup")
    nav2 = get_package_share_directory("nav2_bringup")
    use_sim_time = LaunchConfiguration("use_sim_time")
    return LaunchDescription([
        DeclareLaunchArgument("map", default_value="", description="File map .yaml (bắt buộc)"),
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        OpaqueFunction(function=_check_map),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(bringup, "launch", "ekf.launch.py")),
            launch_arguments={"use_sim_time": use_sim_time}.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(nav2, "launch", "bringup_launch.py")),
            launch_arguments={"map": LaunchConfiguration("map"), "use_sim_time": use_sim_time,
                              "params_file": os.path.join(bringup, "config", "nav2_params.yaml"),
                              "autostart": "true", "use_composition": "False"}.items()),
    ])
