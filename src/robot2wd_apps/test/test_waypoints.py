import math

import pytest

from robot2wd_apps.waypoints import Waypoint, WaypointError, load_waypoints


def _write(tmp_path, text):
    p = tmp_path / "wp.yaml"
    p.write_text(text, encoding="utf-8")
    return str(p)


def test_load_valid(tmp_path):
    path = _write(tmp_path, """
waypoints:
  - {name: kho, x: 2.0, y: 2.0, yaw: 0.0}
  - {name: cua, x: -2.0, y: 1.0, yaw: 1.5708}
""")
    wps = load_waypoints(path)
    assert wps == [Waypoint("kho", 2.0, 2.0, 0.0), Waypoint("cua", -2.0, 1.0, 1.5708)]


def test_yaw_is_optional_and_defaults_to_zero(tmp_path):
    wps = load_waypoints(_write(tmp_path, "waypoints:\n  - {name: a, x: 1, y: 2}\n"))
    assert wps[0].yaw == 0.0


def test_empty_file_raises(tmp_path):
    with pytest.raises(WaypointError, match="trống"):
        load_waypoints(_write(tmp_path, ""))


def test_empty_list_raises(tmp_path):
    with pytest.raises(WaypointError, match="trống"):
        load_waypoints(_write(tmp_path, "waypoints: []\n"))


def test_duplicate_name_raises(tmp_path):
    with pytest.raises(WaypointError, match="trùng"):
        load_waypoints(_write(tmp_path, "waypoints:\n  - {name: a, x: 1, y: 1}\n  - {name: a, x: 2, y: 2}\n"))


def test_missing_field_raises(tmp_path):
    with pytest.raises(WaypointError, match="thiếu"):
        load_waypoints(_write(tmp_path, "waypoints:\n  - {name: a, x: 1}\n"))


def test_non_numeric_coordinate_raises(tmp_path):
    with pytest.raises(WaypointError, match="số"):
        load_waypoints(_write(tmp_path, "waypoints:\n  - {name: a, x: abc, y: 1}\n"))


def test_nan_coordinate_raises(tmp_path):
    with pytest.raises(WaypointError, match="số"):
        load_waypoints(_write(tmp_path, "waypoints:\n  - {name: a, x: .nan, y: 1}\n"))


def test_missing_file_raises():
    with pytest.raises(WaypointError, match="không tìm thấy"):
        load_waypoints("/nonexistent/wp.yaml")
