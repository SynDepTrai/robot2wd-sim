"""Đọc thông số robot từ robot_params.yaml (nguồn duy nhất)."""
import os
from dataclasses import dataclass, fields

import yaml


@dataclass(frozen=True)
class RobotParams:
    wheel_diameter: float
    wheel_width: float
    track: float
    max_linear: float
    max_angular: float
    motor_max_rpm: float
    max_rpm_ratio: float
    chassis_x: float
    chassis_center_x: float
    chassis_y: float
    chassis_z: float
    chassis_cg_x: float
    caster_x: float
    chassis_mass: float
    lidar_height: float
    lidar_x: float
    lidar_yaw: float
    lidar_range_min: float
    lidar_range_max: float
    lidar_hz: float
    lidar_samples: int
    huskylens_x: float
    huskylens_height: float
    huskylens_hfov: float
    huskylens_max_range: float
    imu_yaw: float
    imu_gyro_noise: float
    imu_gyro_bias: float
    imu_accel_noise: float


def default_params_path() -> str:
    from ament_index_python.packages import get_package_share_directory

    return os.path.join(get_package_share_directory("robot2wd_description"), "config", "robot_params.yaml")


def load_params(path: str | None = None) -> RobotParams:
    path = path or default_params_path()
    with open(path, encoding="utf-8") as f:
        data = yaml.safe_load(f)["robot2wd"]
    return RobotParams(**{f.name: data[f.name] for f in fields(RobotParams)})
