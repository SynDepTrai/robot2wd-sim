"""HuskyLens mô phỏng: từ vị trí thật của robot trong Gazebo (/ground_truth/pose) và vị trí các tag trong phòng,
phát /huskylens/detections giống hệt node thật (thuật toán nhận diện tag). Chỉ dùng trong mô phỏng.

Vị trí lắp, góc nhìn, tầm đọc: robot_params.yaml (huskylens_*), là giả định cần đo lại khi có thiết bị.
"""
import math
import os

import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from vision_msgs.msg import Detection2DArray

from robot2wd_description.params import load_params
from robot2wd_vision.detections import blocks_to_msg
from robot2wd_vision.sim_model import Camera, load_tags, visible_blocks


class HuskyLensSim(Node):
    def __init__(self, tags_file=None):
        super().__init__("huskylens_sim")
        default_tags = os.path.join(get_package_share_directory("robot2wd_vision"), "config", "station_tags_sim.yaml")
        self.declare_parameter("tags_file", tags_file or default_tags)
        self.declare_parameter("rate", 10.0)
        self.declare_parameter("frame_id", "huskylens")
        p = load_params()
        self.cam = Camera(x_offset=p.huskylens_x, hfov=p.huskylens_hfov, max_range=p.huskylens_max_range,
                          max_obliquity=math.radians(60))
        self.tags = load_tags(self.get_parameter("tags_file").value)
        self.pose = None
        self.pub = self.create_publisher(Detection2DArray, "/huskylens/detections", 10)
        self.create_subscription(PoseStamped, "/ground_truth/pose", self._on_pose, 10)
        self.create_timer(1.0 / self.get_parameter("rate").value, self._tick)

    def _on_pose(self, m):
        q = m.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.pose = (m.pose.position.x, m.pose.position.y, yaw)

    def _tick(self):
        if self.pose is None:
            return
        blocks = visible_blocks(*self.pose, self.tags, self.cam)
        self.pub.publish(blocks_to_msg(blocks, self.get_clock().now().to_msg(), self.get_parameter("frame_id").value))


def main():
    rclpy.init()
    node = HuskyLensSim()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
