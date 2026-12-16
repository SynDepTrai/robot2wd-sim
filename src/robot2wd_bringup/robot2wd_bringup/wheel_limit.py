"""Giới hạn tốc độ bánh trong mô phỏng, chép đúng cách firmware linorobot2_hardware (Kinematics::calculateRPM) làm:
nếu tổng vòng quay cần cho vận tốc dài và vận tốc quay vượt max_rpm thì thu nhỏ CẢ HAI theo cùng tỉ lệ (giữ độ cong).
Plugin DiffDrive của Gazebo chỉ kẹp v và w riêng rẽ, nên không có giới hạn này.

Node wheel_limiter: /cmd_vel -> /cmd_vel_limited (bridge đưa /cmd_vel_limited vào Gazebo). Chỉ dùng trong mô phỏng.
"""
import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node


def limit_twist(v, w, wheel_diameter, track, max_rpm):
    circumference = math.pi * wheel_diameter
    x_rpm = abs(v) * 60.0 / circumference
    tan_rpm = abs(w) * (track / 2.0) * 60.0 / circumference
    total = x_rpm + tan_rpm
    if total >= max_rpm and total > 0:
        scale = max_rpm / total
        return v * scale, w * scale
    return v, w


class WheelLimiter(Node):
    def __init__(self):
        super().__init__("wheel_limiter")
        from robot2wd_description.params import load_params
        p = load_params()
        self.args = (p.wheel_diameter, p.track, p.motor_max_rpm * p.max_rpm_ratio)
        self.pub = self.create_publisher(Twist, "/cmd_vel_limited", 10)
        self.create_subscription(Twist, "/cmd_vel", self._on_cmd, 10)

    def _on_cmd(self, msg):
        out = Twist()
        out.linear.x, out.angular.z = limit_twist(msg.linear.x, msg.angular.z, *self.args)
        self.pub.publish(out)


def main():
    rclpy.init()
    node = WheelLimiter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
