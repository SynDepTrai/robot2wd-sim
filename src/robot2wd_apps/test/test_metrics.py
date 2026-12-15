import math

import numpy as np
import pytest

from robot2wd_apps.metrics import angle_error, position_error, success_rate, umbmark_error


def test_umbmark_zero_error_when_back_at_start():
    assert umbmark_error((0.3, -0.2), (0.3, -0.2)) == 0.0


def test_umbmark_known_distance_3_4_5():
    assert math.isclose(umbmark_error((0.0, 0.0), (0.3, 0.4)), 0.5)


def test_success_rate_values():
    assert success_rate([True, True, False, True]) == 0.75
    assert success_rate([False]) == 0.0


def test_success_rate_empty_raises():
    with pytest.raises(ValueError, match="trống"):
        success_rate([])


def test_position_error_known_values():
    truth = np.array([[0.0, 0.0], [1.0, 1.0], [2.0, 0.0]])
    est = truth + np.array([0.06, 0.08])  # lệch đúng 0,1 m mỗi điểm
    r = position_error(est, truth)
    assert math.isclose(r["mean"], 0.1) and math.isclose(r["rms"], 0.1) and math.isclose(r["max"], 0.1)


def test_position_error_rms_exceeds_mean_when_errors_vary():
    truth = np.zeros((2, 2))
    est = np.array([[0.0, 0.0], [0.2, 0.0]])
    r = position_error(est, truth)
    assert math.isclose(r["mean"], 0.1) and math.isclose(r["max"], 0.2)
    assert r["rms"] > r["mean"]


def test_position_error_shape_mismatch_raises():
    with pytest.raises(ValueError, match="kích thước"):
        position_error(np.zeros((3, 2)), np.zeros((2, 2)))


def test_position_error_empty_raises():
    with pytest.raises(ValueError, match="trống"):
        position_error(np.zeros((0, 2)), np.zeros((0, 2)))


def test_angle_error_wraps_around_pi():
    # -3,1 rad tương đương 3,183 rad: ước lượng 3,1 thấp hơn thực 0,083 rad (sai số âm), và ngược lại
    assert math.isclose(angle_error(3.1, -3.1), 6.2 - 2 * math.pi, abs_tol=1e-12)
    assert math.isclose(angle_error(-3.1, 3.1), 2 * math.pi - 6.2, abs_tol=1e-12)
