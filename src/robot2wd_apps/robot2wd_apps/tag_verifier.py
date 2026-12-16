"""Xác nhận trạm bằng HuskyLens trong lúc tuần tra: nghe /huskylens/detections (từ huskylens_node thật hoặc
huskylens_sim), áp dụng StationCheck, và nếu đúng tag thì xoay tại chỗ cho tag vào giữa ảnh."""
import time

import rclpy
from geometry_msgs.msg import Twist
from vision_msgs.msg import Detection2DArray

from robot2wd_apps.station_check import StationCheck, align_command


class TagVerifier:
    def __init__(self, node, timeout=5.0, align=True, align_timeout=8.0, min_hits=3, log=print):
        self.node, self.timeout, self.align, self.align_timeout = node, timeout, align, align_timeout
        self.min_hits, self.log = min_hits, log
        self._frames = []
        node.create_subscription(Detection2DArray, "/huskylens/detections", self._on_msg, 10)
        self.cmd = node.create_publisher(Twist, "/cmd_vel", 10)

    def _on_msg(self, msg):
        self._frames.append({int(d.id): d.bbox.center.position.x for d in msg.detections})

    def _spin(self):
        rclpy.spin_once(self.node, timeout_sec=0.05)
        frames, self._frames = self._frames, []
        return frames

    def __call__(self, wp) -> str:
        check = StationCheck(wp.tag, self.min_hits)
        self._frames = []
        end = time.monotonic() + self.timeout
        while time.monotonic() < end:
            for frame in self._spin():
                if check.update(list(frame)) == "confirmed":
                    if self.align:
                        self._align_to(wp.tag)
                    return "confirmed"
        return check.finish()

    def _align_to(self, tag_id):
        end, err = time.monotonic() + self.align_timeout, None
        while time.monotonic() < end:
            for frame in self._spin():
                if tag_id not in frame:
                    continue
                err = frame[tag_id] - 160
                w, done = align_command(frame[tag_id])
                msg = Twist()
                msg.angular.z = w
                self.cmd.publish(msg)
                if done:
                    self.cmd.publish(Twist())
                    self.log(f"TAG_ALIGN id={tag_id} err_px={err:.0f}")
                    return True
        self.cmd.publish(Twist())
        self.log(f"TAG_ALIGN id={tag_id} err_px={'?' if err is None else f'{err:.0f}'} timeout")
        return False
