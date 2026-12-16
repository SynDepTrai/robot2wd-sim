"""Xác nhận trạm bằng tag HuskyLens: logic thuần, không cần ROS."""
from robot2wd_apps.station_check import StationCheck, align_command


def test_confirmed_after_consecutive_hits():
    c = StationCheck(expected_id=2, min_hits=3)
    assert c.update([2]) is None and c.update([2, 5]) is None
    assert c.update([2]) == "confirmed"


def test_a_single_flicker_is_not_enough():
    c = StationCheck(2, min_hits=3)
    for ids in ([2], [], [2], [], [2]):
        assert c.update(ids) is None
    assert c.finish() == "missing"


def test_wrong_station_reports_the_ids_actually_seen():
    c = StationCheck(2, min_hits=3)
    for _ in range(4):
        c.update([5])
    assert c.finish() == "wrong:5"


def test_nothing_seen_is_missing():
    assert StationCheck(1).finish() == "missing"


def test_unlearned_objects_id0_are_ignored():
    c = StationCheck(1, min_hits=2)
    for _ in range(5):
        c.update([0])
    assert c.finish() == "missing"


def test_align_turns_towards_the_tag_and_stops_when_centred():
    w, done = align_command(100)          # tag lệch trái tâm ảnh (160) -> quay trái (w > 0)
    assert w > 0 and not done
    w, done = align_command(220)
    assert w < 0 and not done
    assert align_command(163) == (0.0, True)
    assert abs(align_command(0)[0]) <= 0.4  # bị kẹp
