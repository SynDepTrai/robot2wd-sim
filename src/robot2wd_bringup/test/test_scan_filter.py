"""Bộ lọc LiDAR của robot thật (laser_filters, hộp bao thân robot): không cần Gazebo, quét giả qua /scan_raw."""
import math
import os
import signal
import subprocess
import time

import pytest
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from sensor_msgs.msg import LaserScan

from robot2wd_description.params import load_params

CFG = os.path.join(get_package_share_directory("robot2wd_bringup"), "config", "laser_filter.yaml")


def _box():
    return yaml.safe_load(open(CFG))["scan_to_scan_filter_chain"]["ros__parameters"]["filter1"]["params"]


def test_box_covers_the_whole_robot_body_with_margin():
    p, b = load_params(), _box()
    assert b["box_frame"] == "base_link" and b["invert"] is False
    front, rear = p.chassis_center_x + p.chassis_x / 2, p.chassis_center_x - p.chassis_x / 2
    assert front + 0.01 <= b["max_x"] <= front + 0.05 and rear - 0.05 <= b["min_x"] <= rear - 0.01
    half_y = p.track / 2 + p.wheel_width / 2
    assert b["max_y"] >= half_y + 0.01 and b["min_y"] <= -half_y - 0.01
    assert b["max_y"] < 0.3  # không xoá vật cản thật ở xa


def test_points_on_the_robot_body_are_removed_and_the_rest_kept():
    procs = [subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True) for cmd in (
        ["ros2", "run", "tf2_ros", "static_transform_publisher", "--frame-id", "base_link", "--child-frame-id", "laser",
         "--x", str(load_params().lidar_x), "--z", "0.1175"],
        ["ros2", "run", "laser_filters", "scan_to_scan_filter_chain", "--ros-args", "--params-file", CFG,
         "-r", "scan:=/scan_raw", "-r", "scan_filtered:=/scan"])]
    rclpy.init()
    node = rclpy.create_node("scan_filter_probe")
    try:
        got = []
        node.create_subscription(LaserScan, "/scan", got.append, 10)
        pub = node.create_publisher(LaserScan, "/scan_raw", 10)
        scan = LaserScan()
        scan.header.frame_id = "laser"
        scan.angle_min, scan.angle_max = -math.pi, math.pi
        scan.angle_increment = 2 * math.pi / 360
        scan.range_min, scan.range_max = 0.05, 12.0
        scan.ranges = [2.0] * 360
        scan.ranges[0] = 0.17     # góc -180° (phía sau LiDAR): nằm trên thân robot (ví dụ cột đồng, dây)
        scan.ranges[180] = 0.20   # góc 0 (phía trước): vật cản thật cách mũi xe 15 cm, phải giữ
        scan.ranges[90] = 0.50    # góc -90°: vật cản thật cách 0,5 m, phải giữ
        end = time.time() + 30
        while time.time() < end and not got:
            scan.header.stamp = node.get_clock().now().to_msg()
            pub.publish(scan)
            rclpy.spin_once(node, timeout_sec=0.2)
        assert got, "bộ lọc không phát /scan"
        r = got[-1].ranges
        assert not math.isfinite(r[0]) or r[0] > 0.3, r[0]
        assert math.isclose(r[90], 0.5, abs_tol=1e-6) and math.isclose(r[180], 0.2, abs_tol=1e-6)
    finally:
        node.destroy_node()
        rclpy.shutdown()
        for p in procs:
            os.killpg(os.getpgid(p.pid), signal.SIGINT)
            try:
                p.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(os.getpgid(p.pid), signal.SIGKILL)
