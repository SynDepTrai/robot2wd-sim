from builtin_interfaces.msg import Time

from robot2wd_vision.detections import blocks_to_msg
from robot2wd_vision.huskylens_protocol import Block


def test_blocks_become_detection2d_with_id_and_pixel_box():
    msg = blocks_to_msg([Block(160, 120, 40, 30, 2)], Time(sec=5), "huskylens")
    assert msg.header.frame_id == "huskylens" and msg.header.stamp.sec == 5
    (d,) = msg.detections
    assert d.id == "2" and d.results[0].hypothesis.class_id == "2"
    assert (d.bbox.center.position.x, d.bbox.center.position.y, d.bbox.size_x, d.bbox.size_y) == (160, 120, 40, 30)


def test_round_trip_back_to_blocks():
    from robot2wd_vision.detections import msg_to_blocks
    blocks = [Block(10, 20, 5, 6, 1), Block(300, 200, 10, 20, 3)]
    assert msg_to_blocks(blocks_to_msg(blocks, Time(), "huskylens")) == blocks
