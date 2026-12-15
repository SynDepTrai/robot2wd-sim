import math

from robot2wd_apps.eval_ekf_compare import relative_errors
from robot2wd_apps.eval_nav import BOXES, sample_goals


def test_sample_goals_count_and_reproducible():
    a, b = sample_goals(8, seed=3), sample_goals(8, seed=3)
    assert len(a) == 8 and a == b
    assert a != sample_goals(8, seed=4)


def test_sample_goals_stay_clear_of_boxes_and_walls():
    for gx, gy in sample_goals(200, seed=1):
        assert abs(gx) <= 2.5 and abs(gy) <= 2.5
        for bx, by in BOXES:
            assert max(abs(gx - bx), abs(gy - by)) > 0.2 + 0.55


def test_sample_goals_not_too_close_to_previous():
    goals = sample_goals(50, seed=2, avoid_xy=(0.0, 0.0))
    prev = (0.0, 0.0)
    for g in goals:
        assert math.hypot(g[0] - prev[0], g[1] - prev[1]) >= 0.8
        prev = g


def test_relative_errors_zero_when_estimate_matches_truth_after_frame_alignment():
    # ước lượng ở khung lệch 90° so với thế giới nhưng chuyển động tương đối đúng
    truth0, truth = (1.0, 0.0, 0.0), (2.0, 0.0, 0.5)
    est0, est = (0.0, 0.0, math.pi / 2), (0.0, 1.0, math.pi / 2 + 0.5)
    dyaw, dpos = relative_errors(truth0, truth, est0, est)
    assert abs(dyaw) < 1e-12 and dpos < 1e-12


def test_relative_errors_detect_yaw_drift():
    dyaw, _ = relative_errors((0, 0, 0.0), (0, 0, 0.0), (0, 0, 0.0), (0, 0, 0.1))
    assert math.isclose(dyaw, 0.1)
