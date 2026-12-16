"""Nhiễu odometry cho mô phỏng: odom của Gazebo hoàn hảo, còn encoder thật thì không.

Lấy vận tốc (v, w) từ Gazebo, nhân nhiễu Gauss, cộng độ lệch góc, rồi tích phân lại thành pose.
Chỉ dùng trong sim; robot thật publish /odom/unfiltered trực tiếp từ micro-ROS.
"""
import math
import random
from dataclasses import dataclass

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node


@dataclass
class Pose2D:
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0


class NoisyOdometry:
    def __init__(self, lin_noise, ang_noise, ang_bias, rng=None):
        self.lin_noise, self.ang_noise, self.ang_bias = lin_noise, ang_noise, ang_bias
        self.rng = rng or random.Random()
        self.pose = Pose2D()
        self.last_twist = (0.0, 0.0)

    def noisy_twist(self, v, w):
        moving = abs(v) > 1e-3 or abs(w) > 1e-3  # bánh đứng yên thì encoder không đếm: không có bias
        return (v * (1.0 + self.rng.gauss(0.0, self.lin_noise)),
                w * (1.0 + self.rng.gauss(0.0, self.ang_noise)) + (self.ang_bias if moving else 0.0))

    def step(self, v, w, dt):
        nv, nw = self.noisy_twist(v, w)
        self.last_twist = (nv, nw)  # chính twist này vừa được tích phân thành pose, và là twist sẽ được phát ra
        p = self.pose
        p.yaw += nw * dt
        p.x += nv * math.cos(p.yaw) * dt
        p.y += nv * math.sin(p.yaw) * dt
        return p

    def twist_covariance(self, v, w):
        return {"vx": (self.lin_noise * max(abs(v), 0.05)) ** 2 + 1e-6,
                "wz": (self.ang_noise * max(abs(w), 0.2)) ** 2 + 1e-6}


def noisy_message(odo: "NoisyOdometry", msg: Odometry, dt: float) -> Odometry:
    """Odometry có nhiễu: cả pose lẫn twist đều mang nhiễu (EKF chỉ dùng twist nên twist bắt buộc phải nhiễu)."""
    v, w = msg.twist.twist.linear.x, msg.twist.twist.angular.z
    pose = odo.step(v, w, dt)
    nv, nw = odo.last_twist
    cov = odo.twist_covariance(v, w)
    out = Odometry()
    out.header = msg.header
    out.child_frame_id = msg.child_frame_id
    out.pose.pose.position.x, out.pose.pose.position.y = pose.x, pose.y
    out.pose.pose.orientation.z, out.pose.pose.orientation.w = math.sin(pose.yaw / 2), math.cos(pose.yaw / 2)
    out.twist.twist.linear.x, out.twist.twist.angular.z = nv, nw
    out.twist.covariance[0], out.twist.covariance[35] = cov["vx"], cov["wz"]
    out.twist.covariance[7] = 1e-3  # vy luôn 0 với robot vi sai (firmware: TWIST_COV 0.001)
    for i in (14, 21, 28):  # z, roll, pitch: không đo, phương sai lớn
        out.twist.covariance[i] = 1e3
    out.pose.covariance[0] = out.pose.covariance[7] = 1e-2
    out.pose.covariance[35] = 3e-2
    for i in (14, 21, 28):
        out.pose.covariance[i] = 1e3
    return out


class OdomNoiseNode(Node):
    def __init__(self):
        super().__init__("odom_noise")
        self.declare_parameter("lin_noise", 0.02)
        self.declare_parameter("ang_noise", 0.03)
        self.declare_parameter("ang_bias", 0.0)
        self.declare_parameter("seed", 0)
        g = lambda n: self.get_parameter(n).value
        seed = g("seed")
        self.odo = NoisyOdometry(g("lin_noise"), g("ang_noise"), g("ang_bias"),
                                 random.Random(seed) if seed else None)
        self.prev = None
        self.pub = self.create_publisher(Odometry, "/odom/unfiltered", 10)
        self.create_subscription(Odometry, "/odom/gz", self.on_odom, 10)

    def on_odom(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.prev is None:
            self.prev = t
            return
        dt, self.prev = t - self.prev, t
        if dt <= 0.0:
            return
        out = noisy_message(self.odo, msg, dt)
        self.pub.publish(out)


def main():
    rclpy.init()
    node = OdomNoiseNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
