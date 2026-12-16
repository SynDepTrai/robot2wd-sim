"""Mô phỏng Gazebo + cầu nối ROS 2. Args: headless (mặc định true), use_sim_time (mặc định true)."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, SetEnvironmentVariable
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    bringup = get_package_share_directory("robot2wd_bringup")
    desc = get_package_share_directory("robot2wd_description")
    world = os.path.join(bringup, "worlds", "room.sdf")
    xacro_file = os.path.join(desc, "urdf", "robot2wd.urdf.xacro")
    params_file = os.path.join(desc, "config", "robot_params.yaml")

    headless = LaunchConfiguration("headless")
    use_sim_time = LaunchConfiguration("use_sim_time")
    robot_description = ParameterValue(
        Command(["xacro ", xacro_file, " params_file:=", params_file]), value_type=str)

    return LaunchDescription([
        DeclareLaunchArgument("headless", default_value="true"),
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("odom_ang_bias", default_value="0.0"),
        DeclareLaunchArgument("huskylens", default_value="false",
                              description="true: chạy HuskyLens mô phỏng (tag trong station_tags_sim.yaml)"),
        DeclareLaunchArgument("odom_seed", default_value="0", description="0: ngẫu nhiên; >0: lặp lại được chuỗi nhiễu"),
        SetEnvironmentVariable("LIBGL_ALWAYS_SOFTWARE", "1"),
        ExecuteProcess(
            cmd=["gz", "sim", "-s", "-r", "--headless-rendering", world],
            output="screen", condition=IfCondition(headless)),
        ExecuteProcess(
            cmd=["gz", "sim", "-r", world], output="screen", condition=UnlessCondition(headless)),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": robot_description, "use_sim_time": use_sim_time}]),
        Node(package="ros_gz_sim", executable="create", output="screen",
             arguments=["-world", "room", "-name", "robot2wd", "-topic", "robot_description",
                        "-x", "0", "-y", "0", "-z", "0.02"]),
        Node(package="ros_gz_bridge", executable="parameter_bridge", output="screen",
             parameters=[{"config_file": os.path.join(bringup, "config", "bridge.yaml"),
                          "use_sim_time": use_sim_time}]),
        Node(package="robot2wd_vision", executable="huskylens_sim", output="screen",
             parameters=[{"use_sim_time": use_sim_time}], condition=IfCondition(LaunchConfiguration("huskylens"))),
        Node(package="robot2wd_bringup", executable="wheel_limiter", output="screen",
             parameters=[{"use_sim_time": use_sim_time}]),
        Node(package="robot2wd_bringup", executable="odom_noise", output="screen",
             parameters=[{"use_sim_time": use_sim_time,
                          "ang_bias": ParameterValue(LaunchConfiguration("odom_ang_bias"), value_type=float),
                          "seed": ParameterValue(LaunchConfiguration("odom_seed"), value_type=int)}]),
    ])
