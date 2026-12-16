"""Chuyển khung HuskyLens <-> vision_msgs/Detection2DArray (topic /huskylens/detections). Dùng chung cho node thật và mô phỏng.

Toạ độ theo pixel của ảnh 320 x 240: bbox.center là tâm khung, class_id = ID vật/tag đã học (chuỗi).
"""
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose

from robot2wd_vision.huskylens_protocol import Block


def blocks_to_msg(blocks, stamp, frame_id) -> Detection2DArray:
    msg = Detection2DArray()
    msg.header.stamp, msg.header.frame_id = stamp, frame_id
    for b in blocks:
        d = Detection2D()
        d.header = msg.header
        d.id = str(b.id)
        d.bbox.center.position.x, d.bbox.center.position.y = float(b.x), float(b.y)
        d.bbox.size_x, d.bbox.size_y = float(b.w), float(b.h)
        h = ObjectHypothesisWithPose()
        h.hypothesis.class_id, h.hypothesis.score = str(b.id), 1.0
        d.results.append(h)
        msg.detections.append(d)
    return msg


def msg_to_blocks(msg) -> list:
    return [Block(int(d.bbox.center.position.x), int(d.bbox.center.position.y), int(d.bbox.size_x),
                  int(d.bbox.size_y), int(d.id)) for d in msg.detections]
