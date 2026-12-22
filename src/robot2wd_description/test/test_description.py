import math
import os
import xml.etree.ElementTree as ET

import pytest
import xacro

from robot2wd_description.params import load_params

PKG_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
XACRO = os.path.join(PKG_DIR, "urdf", "robot2wd.urdf.xacro")
YAML = os.path.join(PKG_DIR, "config", "robot_params.yaml")


def test_params_match_spec():
    p = load_params(YAML)
    assert p.wheel_diameter == 0.065
    assert p.track == 0.23
    assert p.max_linear == 0.25
    assert p.max_angular == 1.0
    assert p.lidar_range_max == 12.0
    assert p.lidar_hz == 5.5


def test_load_params_missing_file_raises():
    with pytest.raises(FileNotFoundError):
        load_params("/nonexistent/robot_params.yaml")


def _urdf_root():
    xml = xacro.process_file(XACRO, mappings={"params_file": YAML}).toxml()
    return ET.fromstring(xml)


def test_urdf_has_required_links_and_joints():
    root = _urdf_root()
    links = {l.get("name") for l in root.findall("link")}
    joints = {j.get("name") for j in root.findall("joint")}
    assert {"base_footprint", "base_link", "laser", "imu_link"} <= links
    assert {"left_wheel_joint", "right_wheel_joint"} <= joints


def test_wheel_joint_separation_equals_track():
    p = load_params(YAML)
    root = _urdf_root()
    ys = {}
    for j in root.findall("joint"):
        if j.get("name") in ("left_wheel_joint", "right_wheel_joint"):
            xyz = [float(v) for v in j.find("origin").get("xyz").split()]
            ys[j.get("name")] = xyz[1]
    assert math.isclose(ys["left_wheel_joint"] - ys["right_wheel_joint"], p.track, abs_tol=1e-9)


def test_laser_mount_follows_params():
    """Hướng 0° của A1M8 phụ thuộc cách lắp: lidar_yaw (rad) và lidar_x (m) phải đi thẳng vào joint của laser."""
    p = load_params(YAML)
    joint = next(j for j in _urdf_root().findall("joint") if j.get("name") == "laser_joint")
    xyz = [float(v) for v in joint.find("origin").get("xyz").split()]
    rpy = [float(v) for v in joint.find("origin").get("rpy", "0 0 0").split()]
    assert math.isclose(xyz[0], p.lidar_x) and math.isclose(rpy[2], p.lidar_yaw)
    assert math.isclose(xyz[2] + p.wheel_diameter / 2, p.lidar_height)


def test_huskylens_link_follows_params():
    p = load_params(YAML)
    joint = next(j for j in _urdf_root().findall("joint") if j.get("name") == "huskylens_joint")
    xyz = [float(v) for v in joint.find("origin").get("xyz").split()]
    assert math.isclose(xyz[0], p.huskylens_x)
    assert math.isclose(xyz[2] + p.wheel_diameter / 2, p.huskylens_height)
    assert p.huskylens_height < p.lidar_height  # không che mặt quét của LiDAR


def test_simulated_gyro_has_residual_bias_from_params():
    """MPU6050 được firmware hiệu chỉnh lúc khởi động (CalibrateGyro) nhưng vẫn còn bias nhỏ; IMU mô phỏng phải có bias đó."""
    p = load_params(YAML)
    assert 0 < p.imu_gyro_bias < 0.02
    sensor = next(s for s in _urdf_root().iter("sensor") if s.get("name") == "imu")
    z = sensor.find("imu/angular_velocity/z/noise")
    assert math.isclose(float(z.find("bias_mean").text), p.imu_gyro_bias)


def _origin(root, joint):
    o = next(j for j in root.findall("joint") if j.get("name") == joint).find("origin")
    return [float(v) for v in o.get("xyz").split()], [float(v) for v in o.get("rpy", "0 0 0").split()]


def test_chassis_and_sensors_are_placed_as_on_the_real_robot():
    """Bản vẽ DXF: trục bánh cách đuôi xe 75 mm, nên thân trải từ -0,075 đến +0,175 m; LiDAR trước trục 125 mm."""
    p, root = load_params(YAML), _urdf_root()
    base = next(l for l in root.findall("link") if l.get("name") == "base_link")
    for tag in ("visual", "collision"):
        x = float(base.find(f"{tag}/origin").get("xyz").split()[0])
        length = float(base.find(f"{tag}/geometry/box").get("size").split()[0])
        assert math.isclose(x - length / 2, -0.075) and math.isclose(x + length / 2, 0.175), tag
    assert p.lidar_x == 0.125
    assert math.isclose(_origin(root, "caster_joint")[0][0], p.caster_x)


def test_imu_x_axis_points_to_the_right_of_the_robot():
    """MPU6050 gắn mặt ngửa, mũi tên +Y hướng đầu xe => trục X của cảm biến chỉ sang phải: quay -90 độ so với base_link."""
    _, rpy = _origin(_urdf_root(), "imu_joint")
    assert math.isclose(rpy[0], 0) and math.isclose(rpy[1], 0) and math.isclose(rpy[2], -math.pi / 2, abs_tol=1e-4)
