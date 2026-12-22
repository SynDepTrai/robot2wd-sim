"""Robot thật (Pi 4): micro-ROS agent (Pico) + RPLIDAR A1M8 + robot_state_publisher + SLAM hoặc Nav2.

Ví dụ:
  ros2 launch robot2wd_bringup real.launch.py mode:=slam
  ros2 launch robot2wd_bringup real.launch.py mode:=nav map:=/home/ubuntu/maps/room.yaml

Firmware Pico (linorobot2_hardware) phải phát /odom/unfiltered và /imu/data, nhận /cmd_vel.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _check_mode(context):
    mode = LaunchConfiguration("mode").perform(context)
    if mode not in ("slam", "nav"):
        raise RuntimeError(f"mode phải là 'slam' hoặc 'nav', nhận '{mode}'")
    return []


def generate_launch_description():
    bringup = get_package_share_directory("robot2wd_bringup")
    desc = get_package_share_directory("robot2wd_description")
    mode = LaunchConfiguration("mode")
    use_sim_time = LaunchConfiguration("use_sim_time")
    robot_description = ParameterValue(
        Command(["xacro ", os.path.join(desc, "urdf", "robot2wd.urdf.xacro"),
                 " params_file:=", os.path.join(desc, "config", "robot_params.yaml")]), value_type=str)

    return LaunchDescription([
        DeclareLaunchArgument("mode", default_value="slam", description="slam: xây map | nav: AMCL + Nav2"),
        DeclareLaunchArgument("serial_port", default_value="/dev/robot2wd_pico", description="cổng USB của Pico"),
        DeclareLaunchArgument("micro_ros_baudrate", default_value="921600",
                              description="baud của micro-ROS agent (khớp BAUDRATE trong firmware linorobot2_hardware)"),
        DeclareLaunchArgument("lidar_port", default_value="/dev/robot2wd_lidar", description="cổng USB của RPLIDAR A1M8"),
        DeclareLaunchArgument("huskylens_port", default_value="/dev/robot2wd_huskylens", description="cổng USB của HuskyLens"),
        DeclareLaunchArgument("map", default_value="", description="file map .yaml (bắt buộc khi mode:=nav)"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("huskylens", default_value="false",
                              description="true: chạy huskylens_node đọc HuskyLens qua USB (docs/huskylens.md)"),
        OpaqueFunction(function=_check_mode),

        Node(package="micro_ros_agent", executable="micro_ros_agent", name="micro_ros_agent", output="screen",
             arguments=["serial", "--dev", LaunchConfiguration("serial_port"),
                        "--baudrate", LaunchConfiguration("micro_ros_baudrate")]),
        # respawn: LiDAR cắm sau khi launch, hoặc rút ra cắm lại, thì driver tự chạy lại sau 3 s thay vì mất /scan
        Node(package="sllidar_ros2", executable="sllidar_node", name="sllidar_node", output="screen",
             respawn=True, respawn_delay=3.0,
             parameters=[{"channel_type": "serial", "serial_port": LaunchConfiguration("lidar_port"),
                          "serial_baudrate": 115200, "frame_id": "laser", "inverted": False,
                          "angle_compensate": True}],  # như sllidar_a1_launch.py: không đặt chế độ quét, dùng chế độ điển hình
             remappings=[("scan", "/scan_raw")]),
        # Xoá điểm rơi trên thân robot (config/laser_filter.yaml), phát /scan cho SLAM, AMCL, Nav2
        Node(package="laser_filters", executable="scan_to_scan_filter_chain", name="scan_to_scan_filter_chain",
             output="screen", parameters=[os.path.join(bringup, "config", "laser_filter.yaml")],
             remappings=[("scan", "/scan_raw"), ("scan_filtered", "/scan")]),
        Node(package="robot_state_publisher", executable="robot_state_publisher", output="screen",
             parameters=[{"robot_description": robot_description, "use_sim_time": use_sim_time}]),
        Node(package="robot2wd_vision", executable="huskylens_node", output="screen",
             parameters=[{"port": LaunchConfiguration("huskylens_port")}],
             condition=IfCondition(LaunchConfiguration("huskylens"))),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(bringup, "launch", "slam.launch.py")),
            launch_arguments={"use_sim_time": use_sim_time}.items(),
            condition=IfCondition(PythonExpression(["'", mode, "' == 'slam'"]))),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(bringup, "launch", "nav.launch.py")),
            launch_arguments={"map": LaunchConfiguration("map"), "use_sim_time": use_sim_time}.items(),
            condition=IfCondition(PythonExpression(["'", mode, "' == 'nav'"]))),
    ])
