"""Hai node ROS chạy trong cùng tiến trình: node thật với đường truyền giả, node mô phỏng với pose giả."""
import math
import time

import pytest
import rclpy
from geometry_msgs.msg import PoseStamped
from vision_msgs.msg import Detection2DArray

from robot2wd_vision.huskylens_protocol import CMD_RETURN_BLOCK, CMD_RETURN_INFO, CMD_RETURN_OK, build_frame


@pytest.fixture(autouse=True)
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


class ScriptedBus:
    """Trả OK cho knock và đổi thuật toán, sau đó mỗi lệnh request trả 1 tag ID 4 ở giữa ảnh."""

    def __init__(self):
        self.written, self._data, self.closed = [], bytearray(), False

    def write(self, data):
        self.written.append(bytes(data))
        if data[4] in (0x2C, 0x2D):
            self._data += build_frame(CMD_RETURN_OK)
        else:
            self._data += build_frame(CMD_RETURN_INFO, bytes([1, 0, 1, 0, 1, 0, 0, 0, 0, 0]))
            self._data += build_frame(CMD_RETURN_BLOCK, bytes([160, 0, 120, 0, 30, 0, 30, 0, 4, 0]))

    def read(self, n):
        chunk, self._data = bytes(self._data[:n]), self._data[n:]
        return chunk

    def close(self):
        self.closed = True


def _collect(node, topic, seconds):
    got = []
    sub_node = rclpy.create_node("collector")
    sub_node.create_subscription(Detection2DArray, topic, got.append, 10)
    end = time.time() + seconds
    while time.time() < end and not got:
        rclpy.spin_once(node, timeout_sec=0.05)
        rclpy.spin_once(sub_node, timeout_sec=0.05)
    sub_node.destroy_node()
    return got


def test_real_node_publishes_tags_read_from_the_device():
    from robot2wd_vision.huskylens_node import HuskyLensNode
    bus = ScriptedBus()
    node = HuskyLensNode(transport_factory=lambda: bus)
    got = _collect(node, "/huskylens/detections", 5.0)
    node.destroy_node()
    assert got and got[0].detections[0].id == "4" and got[0].header.frame_id == "huskylens"
    assert bus.written[1][4] == 0x2D and bus.written[1][5] == 5  # chuyển sang nhận diện tag


def test_real_node_survives_missing_device():
    from robot2wd_vision.huskylens_node import HuskyLensNode

    def no_device():
        raise FileNotFoundError("/dev/robot2wd_huskylens")
    node = HuskyLensNode(transport_factory=no_device)
    for _ in range(5):
        rclpy.spin_once(node, timeout_sec=0.05)
    assert not node.connected
    node.destroy_node()


def test_real_node_waits_for_k210_reboot_without_reopening_port():
    """Khi K210 khởi động lại sau lúc mở cổng USB, node phải giữ nguyên cổng mở chờ KNOCK thay vì đóng/mở lặp."""
    from robot2wd_vision.huskylens_node import HuskyLensNode

    class BootingBus(ScriptedBus):
        def __init__(self, silent_knocks):
            super().__init__()
            self._silent = silent_knocks

        def write(self, data):
            if data[4] == 0x2C and self._silent > 0:
                self.written.append(bytes(data))
                self._silent -= 1
                return
            super().write(data)

    opens = 0
    bus = BootingBus(silent_knocks=3)

    def factory():
        nonlocal opens
        opens += 1
        return bus

    node = HuskyLensNode(transport_factory=factory)
    assert node.connected and opens == 1 and not bus.closed
    node.destroy_node()


def test_real_node_closes_the_port_when_the_device_stops_answering():
    """Rút cáp USB: phải đóng cổng cũ, nếu không lần kết nối lại không mở được cổng."""
    from robot2wd_vision.huskylens_node import HuskyLensNode
    bus = ScriptedBus()
    node = HuskyLensNode(transport_factory=lambda: bus)
    assert node.connected

    def unplugged(_):
        raise OSError("device disconnected")
    bus.write = unplugged
    end = time.time() + 1.0
    while time.time() < end and not bus.closed:
        rclpy.spin_once(node, timeout_sec=0.05)
    assert bus.closed
    node.destroy_node()


def test_sim_node_reports_tag_in_front_of_robot(tmp_path):
    from robot2wd_vision.huskylens_sim import HuskyLensSim
    tags = tmp_path / "tags.yaml"
    tags.write_text("tags:\n  - {id: 7, x: 1.0, y: 0.0, yaw: 3.14159, size: 0.1}\n", encoding="utf-8")
    node = HuskyLensSim(tags_file=str(tags))
    pub_node = rclpy.create_node("pose_pub")
    pub = pub_node.create_publisher(PoseStamped, "/ground_truth/pose", 10)
    pose = PoseStamped()
    pose.pose.orientation.w = 1.0
    got = []
    sub = pub_node.create_subscription(Detection2DArray, "/huskylens/detections", got.append, 10)
    end = time.time() + 5
    while time.time() < end and not any(m.detections for m in got):
        pub.publish(pose)
        rclpy.spin_once(node, timeout_sec=0.05)
        rclpy.spin_once(pub_node, timeout_sec=0.05)
    hit = next(m for m in got if m.detections)
    assert hit.detections[0].id == "7"
    assert abs(hit.detections[0].bbox.center.position.x - 160) <= 2  # tag thẳng phía trước
    node.destroy_node()
    pub_node.destroy_node()
