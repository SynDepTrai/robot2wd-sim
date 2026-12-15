"""Tiện ích dùng chung cho các script đánh giá chạy trong sim (cần /ground_truth/pose)."""
import contextlib
import csv
import math
import os
import signal
import subprocess
import time

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter

from robot2wd_apps.metrics import angle_error


def yaw_of(q) -> float:
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class EvalNode(Node):
    """Node thu vị trí thật + các nguồn odometry, và lái robot bằng /cmd_vel."""

    def __init__(self, name, odom_topics=("/odom",)):
        super().__init__(name, parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)])
        self.truth = None
        self.odom = {}
        self.pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.create_subscription(PoseStamped, "/ground_truth/pose", self._on_truth, 10)
        for t in odom_topics:
            self.create_subscription(Odometry, t, lambda m, t=t: self.odom.__setitem__(
                t, (m.pose.pose.position.x, m.pose.pose.position.y, yaw_of(m.pose.pose.orientation))), 10)

    def _on_truth(self, m):
        self.truth = (m.pose.position.x, m.pose.position.y, yaw_of(m.pose.orientation))

    def spin(self, seconds=0.05):
        rclpy.spin_once(self, timeout_sec=seconds)

    def wait_ready(self, odom_topic="/odom", timeout=60.0):
        """Chờ có vị trí thật và odometry. Dùng đồng hồ THẬT: khi sim không chạy, đồng hồ ROS (use_sim_time) đứng yên."""
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            self.spin(0.1)
            if self.truth is not None and odom_topic in self.odom:
                return True
        return False

    def cmd(self, v=0.0, w=0.0):
        m = Twist()
        m.linear.x, m.angular.z = float(v), float(w)
        self.pub.publish(m)

    def wait_sim_seconds(self, seconds):
        """Chờ `seconds` giây theo đồng hồ sim, nhưng không quá max(30, 20 x seconds) giây thật (sim dừng thì báo lỗi)."""
        t0 = self.get_clock().now()
        wall_end = time.monotonic() + max(30.0, 20.0 * seconds)
        while (self.get_clock().now() - t0).nanoseconds < seconds * 1e9:
            if time.monotonic() > wall_end:
                raise TimeoutError(f"đồng hồ sim không chạy (chờ {seconds}s sim quá {max(30.0, 20.0 * seconds):.0f}s thật)")
            self.spin(0.05)


def place_robot(x, y, yaw=0.0):
    """Đặt robot tại (x, y, yaw) trong Gazebo bằng dịch vụ set_pose (không đổi odometry)."""
    req = (f'name: "robot2wd", position: {{x: {x}, y: {y}, z: 0.02}}, '
           f'orientation: {{z: {math.sin(yaw / 2)}, w: {math.cos(yaw / 2)}}}')
    r = subprocess.run(["gz", "service", "-s", "/world/room/set_pose", "--reqtype", "gz.msgs.Pose",
                        "--reptype", "gz.msgs.Boolean", "--timeout", "3000", "--req", req],
                       capture_output=True, text=True, timeout=30)
    if "true" not in r.stdout:
        raise RuntimeError(f"set_pose thất bại: {r.stdout} {r.stderr}")


def drive_square(node, side=1.5, ccw=True, odom_topic="/odom", v=0.10, turn_w=0.5, on_tick=None, leg_timeout=180.0):
    """Chạy hình vuông hở (điều khiển theo odometry). on_tick() gọi mỗi vòng lặp để lấy mẫu.

    leg_timeout: số giây thật tối đa cho mỗi cạnh hoặc mỗi lần xoay; quá hạn thì dừng robot và ném TimeoutError."""
    sign = 1.0 if ccw else -1.0
    tick = on_tick or (lambda: None)

    def guard(deadline):
        if time.monotonic() > deadline:
            node.cmd(0.0, 0.0)
            raise TimeoutError(f"robot không hoàn thành cạnh/góc quay trong {leg_timeout:.0f}s (odometry đứng yên?)")

    for _ in range(4):
        x0, y0, _ = node.odom[odom_topic]
        deadline = time.monotonic() + leg_timeout
        while True:
            guard(deadline)
            node.spin(0.05)
            tick()
            x, y, _ = node.odom[odom_topic]
            if math.hypot(x - x0, y - y0) >= side:
                break
            node.cmd(v, 0.0)
        node.cmd(0.0, 0.0)
        node.wait_sim_seconds(0.3)
        yaw0 = node.odom[odom_topic][2]
        deadline = time.monotonic() + leg_timeout
        while True:
            guard(deadline)
            node.spin(0.05)
            tick()
            turned = sign * angle_error(node.odom[odom_topic][2], yaw0)
            remaining = math.pi / 2 - turned
            if remaining <= 0.005:
                break
            node.cmd(0.0, sign * max(0.12, min(turn_w, 1.5 * remaining)))
        node.cmd(0.0, 0.0)
        node.wait_sim_seconds(0.3)


def write_csv(path, header, rows):
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(header)
        w.writerows(rows)


@contextlib.contextmanager
def time_limit(seconds, message):
    """Giới hạn thời gian thật cho một đoạn code chặn (ví dụ waitUntilNav2Active vốn không có timeout)."""
    def _expired(*_):
        raise TimeoutError(message)
    old = signal.signal(signal.SIGALRM, _expired)
    signal.alarm(int(seconds))
    try:
        yield
    finally:
        signal.alarm(0)
        signal.signal(signal.SIGALRM, old)
