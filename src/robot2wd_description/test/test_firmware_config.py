"""firmware/robot2wd_pico_config.h (cấu hình cho linorobot2_hardware) phải khớp robot_params.yaml và dây nối hợp lệ trên Pico."""
import math
import os
import re

import pytest

from robot2wd_description.params import load_params

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
HEADER = os.path.join(REPO, "firmware", "robot2wd_pico_config.h")
YAML = os.path.join(REPO, "src", "robot2wd_description", "config", "robot_params.yaml")
PICO_GPIO = set(range(0, 23)) | {26, 27, 28}


@pytest.fixture(scope="module")
def cfg():
    text = open(HEADER, encoding="utf-8").read()
    defines = {}
    for line in text.splitlines():
        m = re.match(r"\s*#define\s+(\w+)(?:\s+([^/]+?))?\s*(?://.*)?$", line)
        if m:
            assert m.group(1) not in defines or m.group(1) in ("PICO_CONFIG_H", "PWM_MAX", "PWM_MIN"), \
                f"{m.group(1)} định nghĩa hai lần"
            defines[m.group(1)] = (m.group(2) or "").strip()
    return defines


def _num(cfg, name):
    return float(cfg[name])


def test_selects_l298n_driver_and_mpu6050(cfg):
    assert "USE_GENERIC_2_IN_MOTOR_DRIVER" in cfg       # L298N: IN1/IN2 hướng + ENA (PWM) — tháo jumper ENA/ENB
    assert "USE_MPU6050_IMU" in cfg
    assert "USE_BTS7960_MOTOR_DRIVER" not in cfg
    assert cfg["LINO_BASE"] == "DIFFERENTIAL_DRIVE"


def test_geometry_matches_robot_params(cfg):
    p = load_params(YAML)
    assert math.isclose(_num(cfg, "WHEEL_DIAMETER"), p.wheel_diameter)
    assert math.isclose(_num(cfg, "LR_WHEELS_DISTANCE"), p.track)


def test_motor_limit_allows_the_navigation_speed(cfg):
    p = load_params(YAML)
    rpm = _num(cfg, "MOTOR_MAX_RPM") * _num(cfg, "MAX_RPM_RATIO")
    assert _num(cfg, "MOTOR_MAX_RPM") == 50                      # GM25-370 50 rpm (BOM)
    assert p.max_linear <= math.pi * p.wheel_diameter * rpm / 60  # Nav2 không đòi nhanh hơn firmware cho phép


def test_pins_are_unique_valid_and_encoders_consecutive(cfg):
    pins = {}
    for n in range(1, 5):
        for kind in ("ENCODER_A", "ENCODER_B", "PWM", "IN_A", "IN_B"):
            pins[f"MOTOR{n}_{kind}"] = int(cfg[f"MOTOR{n}_{kind}"])
        assert pins[f"MOTOR{n}_ENCODER_B"] == pins[f"MOTOR{n}_ENCODER_A"] + 1, f"encoder {n} phải là 2 chân liền nhau"
    pins["SDA_PIN"], pins["SCL_PIN"], pins["BATTERY_PIN"] = (int(cfg[k]) for k in ("SDA_PIN", "SCL_PIN", "BATTERY_PIN"))
    used = list(pins.values())
    assert len(used) == len(set(used)), f"chân bị trùng: {sorted(used)}"
    assert set(used) <= PICO_GPIO, f"chân không có trên Pico: {set(used) - PICO_GPIO}"


def test_serial_baud_matches_real_launch_default(cfg):
    assert cfg.get("BAUDRATE", "921600") == "921600"


def test_encoder_counts_are_flagged_until_calibrated(cfg):
    """Số xung/vòng của GM25-370 chưa đo: file phải cảnh báo khi build cho tới khi đo bằng công cụ calibration."""
    text = open(HEADER, encoding="utf-8").read()
    assert "COUNTS_PER_REV_CALIBRATED" in cfg
    if cfg["COUNTS_PER_REV_CALIBRATED"] == "0":
        assert "#warning" in text


def test_motor_limits_match_robot_params(cfg):
    """Mô phỏng (wheel_limiter) và firmware dùng cùng giới hạn vòng quay."""
    p = load_params(YAML)
    assert _num(cfg, "MOTOR_MAX_RPM") == p.motor_max_rpm and _num(cfg, "MAX_RPM_RATIO") == p.max_rpm_ratio
