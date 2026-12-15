#!/usr/bin/env python3
"""Lái robot một vòng quanh phòng (tốc độ = max_linear trong robot_params.yaml) rồi lưu map bằng nav2 map_saver_cli.

Dùng: explore_and_save_map.py --out maps/room
Vị trí điều khiển lấy từ TF map->base_footprint (đã được SLAM hiệu chỉnh), dự phòng bằng /odom.
"""
import argparse
import math
import os
import subprocess
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from robot2wd_description.params import load_params
from tf2_ros import Buffer, TransformListener

# Vòng đi quanh phòng 6x6 m, tránh 3 hộp (xem worlds/room.sdf)
WAYPOINTS = [(2.2, -0.5), (2.2, -2.4), (-2.2, -2.4), (-2.2, 2.2), (2.2, 2.2), (2.2, -0.5), (0.0, 0.0)]
MAX_V = load_params().max_linear  # nguồn: robot_params.yaml
TURN_W, GOAL_TOL = 0.6, 0.15


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class Explorer(Node):
    def __init__(self):
        super().__init__("explore_and_save_map", parameter_overrides=[
            rclpy.parameter.Parameter("use_sim_time", rclpy.Parameter.Type.BOOL, True)])
        self.pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.map_seen = False
        self.create_subscription(OccupancyGrid, "/map", self._on_map,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def _on_map(self, _):
        self.map_seen = True

    def pose(self):
        try:
            t = self.tf.lookup_transform("map", "base_footprint", rclpy.time.Time())
        except Exception:
            return None
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return t.transform.translation.x, t.transform.translation.y, yaw

    def wait_ready(self, timeout=120.0):
        end = time.monotonic() + timeout  # đồng hồ thật: khi sim không chạy, đồng hồ ROS (use_sim_time) đứng yên
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.map_seen and self.pose() is not None:
                return True
        return False

    def goto(self, gx, gy, timeout=300.0):
        end = time.monotonic() + timeout  # giây thật tối đa cho mỗi điểm
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            p = self.pose()
            if p is None:
                continue
            x, y, yaw = p
            dist = math.hypot(gx - x, gy - y)
            if dist < GOAL_TOL:
                self.pub.publish(Twist())
                return True
            err = wrap(math.atan2(gy - y, gx - x) - yaw)
            cmd = Twist()
            if abs(err) > 0.35:
                cmd.angular.z = math.copysign(TURN_W, err)
            else:
                cmd.linear.x = MAX_V
                cmd.angular.z = max(-0.8, min(0.8, 1.2 * err))
            self.pub.publish(cmd)
        self.pub.publish(Twist())
        return False


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ready-timeout", type=float, default=120.0, help="giây thật chờ SLAM sẵn sàng")
    ap.add_argument("--out", required=True, help="tiền tố file map, ví dụ maps/room")
    args = ap.parse_args()
    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)

    rclpy.init()
    node = Explorer()
    try:
        if not node.wait_ready(args.ready_timeout):
            print("LỖI: SLAM chưa sẵn sàng (không có /map hoặc TF map->base_footprint)", file=sys.stderr)
            return 1
        for i, (gx, gy) in enumerate(WAYPOINTS):
            if not node.goto(gx, gy):
                print(f"LỖI: không tới được điểm {i} ({gx}, {gy})", file=sys.stderr)
                return 1
        # nghỉ để slam_toolbox cập nhật map lần cuối
        for _ in range(60):
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return subprocess.call(["ros2", "run", "nav2_map_server", "map_saver_cli", "-f", args.out,
                            "--ros-args", "-p", "use_sim_time:=true", "-p", "save_map_timeout:=15.0"])


if __name__ == "__main__":
    sys.exit(main())
