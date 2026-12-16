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


def test_invalid_yaml_raises_waypoint_error(tmp_path):
    with pytest.raises(WaypointError, match="YAML"):
        load_waypoints(_write(tmp_path, "waypoints:\n  - {name: a, x: 1, y: [\n"))


def test_waypoints_not_a_list_raises(tmp_path):
    with pytest.raises(WaypointError, match="danh sách"):
        load_waypoints(_write(tmp_path, "waypoints: 5\n"))


def test_directory_path_raises(tmp_path):
    with pytest.raises(WaypointError, match="không đọc được"):
        load_waypoints(str(tmp_path))


def test_unknown_key_is_rejected_instead_of_silently_defaulting(tmp_path):
    """Gõ nhầm 'yew' thay cho 'yaw' từng bị bỏ qua âm thầm và yaw thành 0."""
    with pytest.raises(WaypointError, match="yew"):
        load_waypoints(_write(tmp_path, "waypoints:\n  - {name: a, x: 1, y: 1, yew: 1.57}\n"))


def test_optional_tag_id(tmp_path):
    wps = load_waypoints(_write(tmp_path, "waypoints:\n  - {name: a, x: 1, y: 1, tag: 3}\n  - {name: b, x: 2, y: 2}\n"))
    assert wps[0].tag == 3 and wps[1].tag is None


def test_invalid_tag_id_raises(tmp_path):
    for bad in ("0", "-1", "abc", "1.5"):
        with pytest.raises(WaypointError, match="tag"):
            load_waypoints(_write(tmp_path, f"waypoints:\n  - {{name: a, x: 1, y: 1, tag: {bad}}}\n"))
