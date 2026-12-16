"""Mô hình HuskyLens mô phỏng: chiếu tag (vị trí đã biết trong phòng) lên ảnh 320 x 240 theo vị trí thật của robot."""
import math

from robot2wd_vision.sim_model import Camera, Tag, visible_blocks

CAM = Camera(x_offset=0.0, hfov=math.radians(60), max_range=1.5, max_obliquity=math.radians(60))
F = 160 / math.tan(math.radians(30))  # tiêu cự theo pixel


def test_tag_straight_ahead_is_centred_with_size_from_distance():
    (b,) = visible_blocks(0, 0, 0, [Tag(id=1, x=1.0, y=0, yaw=math.pi, size=0.1)], CAM)
    assert b.id == 1 and b.x == 160 and b.y == 120
    assert b.w == round(F * 0.1 / 1.0) and b.h == round(F * 0.1 / 1.0)


def test_tag_to_the_left_appears_left_of_centre():
    (b,) = visible_blocks(0, 0, 0, [Tag(1, 1.0, 0.3, math.pi, 0.1)], CAM)
    assert b.x == round(160 - F * 0.3)


def test_camera_offset_and_robot_heading_are_applied():
    cam = Camera(x_offset=0.1, hfov=math.radians(60), max_range=1.5, max_obliquity=math.radians(60))
    (b,) = visible_blocks(0, 0, math.pi / 2, [Tag(1, 0, 1.1, -math.pi / 2, 0.1)], cam)
    assert b.x == 160 and b.w == round(F * 0.1 / 1.0)  # camera ở (0, 0.1): tag cách đúng 1 m phía trước


def test_out_of_view_cases_return_nothing():
    tags = [Tag(1, -1.0, 0, 0, 0.1),          # phía sau robot
            Tag(2, 1.0, 1.0, math.pi, 0.1),   # lệch 45° > nửa góc nhìn 30°
            Tag(3, 2.0, 0, math.pi, 0.1),     # xa hơn 1,5 m
            Tag(4, 1.0, 0, 0.0, 0.1)]         # mặt tag quay đi (nhìn mặt sau)
    assert visible_blocks(0, 0, 0, tags, CAM) == []


def test_oblique_tag_is_narrower_but_still_seen():
    (b,) = visible_blocks(0, 0, 0, [Tag(1, 1.0, 0, math.pi + math.radians(50), 0.1)], CAM)
    assert b.w == round(F * 0.1 * math.cos(math.radians(50)) / 1.0) and b.h == round(F * 0.1)


def test_load_tags_file(tmp_path):
    from robot2wd_vision.sim_model import load_tags
    p = tmp_path / "t.yaml"
    p.write_text("tags:\n  - {id: 2, x: 1.0, y: 2.0, yaw: 0.5, size: 0.1}\n", encoding="utf-8")
    assert load_tags(str(p)) == [Tag(2, 1.0, 2.0, 0.5, 0.1)]
