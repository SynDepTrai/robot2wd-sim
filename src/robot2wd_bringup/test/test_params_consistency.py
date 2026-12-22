"""nav2_params.yaml phải khớp robot_params.yaml: sửa thông số robot mà Nav2 giữ giá trị cũ là lỗi âm thầm (review I4, I5)."""
import math
import os

import pytest
import yaml
from ament_index_python.packages import get_package_share_directory

from robot2wd_description.params import load_params

NAV = os.path.join(get_package_share_directory("robot2wd_bringup"), "config", "nav2_params.yaml")


@pytest.fixture(scope="module")
def nav():
    return yaml.safe_load(open(NAV, encoding="utf-8"))


@pytest.fixture(scope="module")
def p():
    return load_params()


def _costmaps(nav):
    return {"local": nav["local_costmap"]["local_costmap"]["ros__parameters"],
            "global": nav["global_costmap"]["global_costmap"]["ros__parameters"]}


def test_controller_and_smoother_speeds_match_robot_limits(nav, p):
    assert nav["controller_server"]["ros__parameters"]["FollowPath"]["desired_linear_vel"] == p.max_linear
    vs = nav["velocity_smoother"]["ros__parameters"]
    assert vs["max_velocity"][0] == p.max_linear and vs["max_velocity"][2] == p.max_angular
    assert vs["min_velocity"][0] == -p.max_linear and vs["min_velocity"][2] == -p.max_angular


def test_footprint_covers_chassis_and_wheels(nav, p):
    front, rear = p.chassis_center_x + p.chassis_x / 2, p.chassis_center_x - p.chassis_x / 2
    half_y = max(p.chassis_y / 2, p.track / 2 + p.wheel_width / 2)  # bánh nhô ra ngoài khung
    for name, cm in _costmaps(nav).items():
        pts = yaml.safe_load(cm["footprint"]) if isinstance(cm["footprint"], str) else cm["footprint"]
        xs, ys = [q[0] for q in pts], [q[1] for q in pts]
        assert math.isclose(max(xs), front) and math.isclose(min(xs), rear), name
        assert math.isclose(max(ys), half_y) and math.isclose(min(ys), -half_y), f"{name}: footprint thiếu bánh xe"


def test_lidar_inf_readings_are_valid_for_clearing(nav):
    """Review Focus #2: tia không trúng gì (inf) phải xoá costmap chứ không bị bỏ qua hay tạo vật cản."""
    for name, cm in _costmaps(nav).items():
        assert cm["obstacle_layer"]["scan"]["inf_is_valid"] is True, name
        assert cm["obstacle_layer"]["scan"]["obstacle_max_range"] <= 6.0 < 12.0, name


def test_amcl_does_not_assume_a_start_pose_for_the_real_robot(nav):
    assert nav["amcl"]["ros__parameters"]["set_initial_pose"] is False


def test_costmaps_wait_long_enough_for_the_user_to_set_the_initial_pose(nav):
    for name, cm in _costmaps(nav).items():
        assert cm["initial_transform_timeout"] >= 300.0, name


def test_explore_script_reads_speed_limit_from_robot_params(p):
    """I5 (review): đổi max_linear trong robot_params.yaml phải đổi cả tốc độ lái của script khám phá map."""
    import importlib.util
    path = os.path.join(os.path.dirname(__file__), "..", "scripts", "explore_and_save_map.py")
    src = open(path, encoding="utf-8").read()
    assert "0.25" not in src and "0.14" not in src, "explore_and_save_map.py ghi cứng tốc độ thay vì đọc robot_params.yaml"
    spec = importlib.util.spec_from_file_location("explore_and_save_map", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    assert mod.MAX_V == p.max_linear


def test_ekf_uses_zero_lateral_velocity_constraint_like_linorobot2():
    """Robot vi sai không trượt ngang: fuse vy (= 0) từ odom như linorobot2_base/config/ekf.yaml."""
    share = get_package_share_directory("robot2wd_bringup")
    ekf = yaml.safe_load(open(os.path.join(share, "config", "ekf.yaml")))["ekf_filter_node"]["ros__parameters"]
    cmp = yaml.safe_load(open(os.path.join(share, "config", "ekf_compare.yaml")))
    for cfg in (ekf, cmp["ekf_with_imu"]["ros__parameters"], cmp["ekf_no_imu"]["ros__parameters"]):
        c = cfg["odom0_config"]
        assert c[6] and c[7] and c[11], "phải fuse vx, vy, vyaw từ odom"


def test_ekf_compare_has_gyro_only_yaw_variant():
    """Biến thể thứ 3: vận tốc góc chỉ lấy từ IMU (encoder chỉ cho vx, vy), để kiểm chứng việc EKF 'trung bình hoá' bias encoder."""
    share = get_package_share_directory("robot2wd_bringup")
    cmp = yaml.safe_load(open(os.path.join(share, "config", "ekf_compare.yaml")))
    assert set(cmp) == {"ekf_with_imu", "ekf_no_imu", "ekf_imu_yaw"}
    v = cmp["ekf_imu_yaw"]["ros__parameters"]
    assert v["odom0_config"][6] and v["odom0_config"][7] and not v["odom0_config"][11]
    assert v["imu0_config"][11]
    launch = open(os.path.join(share, "launch", "ekf_compare.launch.py"), encoding="utf-8").read()
    assert "/odom/imu_yaw" in launch


def _walk(d, path=""):
    if isinstance(d, dict):
        for k, v in d.items():
            yield from _walk(v, f"{path}.{k}" if path else k)
    else:
        yield path, d


def test_every_nav2_node_uses_base_footprint_and_respects_the_speed_limit(nav, p):
    for path, value in _walk(nav):
        key = path.rsplit(".", 1)[-1]
        if key in ("robot_base_frame", "base_frame_id", "base_frame"):
            assert value == "base_footprint", path
        if key in ("v_linear_max", "desired_linear_vel", "max_vel_x", "max_speed_xy"):
            assert value <= p.max_linear, f"{path} = {value} > {p.max_linear}"
    assert "loopback_simulator" not in nav   # chỉ dùng cho mô phỏng không có Gazebo, không dùng ở đây


def test_behavior_tree_tolerates_a_busy_cpu(nav):
    """Với mặc định 20 ms, máy tải nặng làm Nav2 huỷ đích vì "Timed out while waiting for action server"."""
    assert nav["bt_navigator"]["ros__parameters"]["default_server_timeout"] >= 200
