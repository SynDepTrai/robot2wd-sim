"""Giới hạn tốc độ bánh trong mô phỏng: chép đúng Kinematics::calculateRPM của linorobot2_hardware (jazzy)."""
import math

from robot2wd_bringup.wheel_limit import limit_twist

D, TRACK, MAX_RPM = 0.065, 0.23, 130 * 0.85
WHEEL_MAX = MAX_RPM * math.pi * D / 60  # m/s ở vành bánh


def test_within_limits_is_unchanged():
    assert limit_twist(0.25, 0.0, D, TRACK, MAX_RPM) == (0.25, 0.0)   # 73,5 rpm < 110,5
    assert limit_twist(0.0, 1.0, D, TRACK, MAX_RPM) == (0.0, 1.0)     # 33,8 rpm < 110,5
    assert limit_twist(0.25, 1.0, D, TRACK, MAX_RPM) == (0.25, 1.0)   # bánh ngoài 107 rpm: vẫn đủ


def test_combined_command_is_scaled_down_keeping_the_curvature():
    v, w = limit_twist(0.40, 1.0, D, TRACK, MAX_RPM)
    assert math.isclose(v / w, 0.40 / 1.0)                          # giữ nguyên độ cong quỹ đạo
    assert math.isclose(abs(v) + abs(w) * TRACK / 2, WHEEL_MAX, rel_tol=1e-9)  # bánh ngoài chạm đúng giới hạn


def test_reverse_and_negative_turns_are_symmetric():
    v, w = limit_twist(-0.40, -1.0, D, TRACK, MAX_RPM)
    assert v < 0 and w < 0 and math.isclose(abs(v) + abs(w) * TRACK / 2, WHEEL_MAX, rel_tol=1e-9)
