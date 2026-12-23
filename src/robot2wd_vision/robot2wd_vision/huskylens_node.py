"""Node đọc HuskyLens thật qua USB và phát /huskylens/detections (vision_msgs/Detection2DArray).

  ros2 run robot2wd_vision huskylens_node --ros-args -p algorithm:=tag_recognition -p rate:=10.0

Mất kết nối (chưa cắm, sai cổng, sai baud) thì báo lỗi và tự thử lại mỗi 2 s, không thoát.
"""
import rclpy
from rclpy.node import Node
from vision_msgs.msg import Detection2DArray

from robot2wd_vision.detections import blocks_to_msg
from robot2wd_vision.huskylens_device import HuskyLens, SerialTransport
from robot2wd_vision.huskylens_protocol import ALGORITHMS


class HuskyLensNode(Node):
    def __init__(self, transport_factory=None):
        super().__init__("huskylens")
        self.declare_parameter("port", "/dev/robot2wd_huskylens")
        self.declare_parameter("baudrate", 3000000)
        self.declare_parameter("algorithm", "tag_recognition")
        self.declare_parameter("rate", 10.0)
        self.declare_parameter("frame_id", "huskylens")
        self.declare_parameter("timeout", 0.1)
        self.declare_parameter("connect_timeout", 4.0)
        g = lambda n: self.get_parameter(n).value
        if g("algorithm") not in ALGORITHMS:
            raise ValueError(f"algorithm phải là một trong {sorted(ALGORITHMS)}")
        self._factory = transport_factory or (lambda: SerialTransport(g("port"), g("baudrate")))
        self._lens = None
        self.pub = self.create_publisher(Detection2DArray, "/huskylens/detections", 10)
        self.create_timer(1.0 / g("rate"), self._poll)
        self.create_timer(2.0, self._connect)
        self._connect()

    @property
    def connected(self):
        return self._lens is not None

    def _connect(self):
        if self._lens is not None:
            return
        lens = None
        try:
            lens = HuskyLens(self._factory(), timeout=self.get_parameter("timeout").value)
            lens.knock(wait=self.get_parameter("connect_timeout").value)
            lens.set_algorithm(self.get_parameter("algorithm").value)
        except (OSError, TimeoutError) as e:
            if lens is not None:
                lens.close()  # giữ cổng mở thì lần thử sau không mở lại được
            self.get_logger().error(f"chưa kết nối được HuskyLens: {e}; thử lại sau 2 s",
                                    throttle_duration_sec=10.0)
            return
        self._lens = lens
        self.get_logger().info(f"đã kết nối HuskyLens, thuật toán {self.get_parameter('algorithm').value}")

    def _poll(self):
        if self._lens is None:
            return
        try:
            result = self._lens.request_blocks()
        except (OSError, TimeoutError) as e:
            self.get_logger().warning(f"mất kết nối HuskyLens: {e}")
            self._lens.close()
            self._lens = None
            return
        self.pub.publish(blocks_to_msg(result.blocks, self.get_clock().now().to_msg(),
                                       self.get_parameter("frame_id").value))


def main():
    rclpy.init()
    node = HuskyLensNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
