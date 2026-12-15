import math
import random

from robot2wd_bringup.odom_noise import NoisyOdometry


def test_zero_noise_integrates_straight_line():
    odo = NoisyOdometry(lin_noise=0.0, ang_noise=0.0, ang_bias=0.0, rng=random.Random(0))
    for _ in range(50):
        pose = odo.step(v=0.1, w=0.0, dt=0.1)
    assert math.isclose(pose.x, 0.5, abs_tol=1e-9) and math.isclose(pose.y, 0.0, abs_tol=1e-9)


def test_zero_noise_integrates_quarter_turn():
    odo = NoisyOdometry(lin_noise=0.0, ang_noise=0.0, ang_bias=0.0, rng=random.Random(0))
    for _ in range(100):
        pose = odo.step(v=0.0, w=math.pi / 2 / 10.0, dt=0.1)
    assert math.isclose(pose.yaw, math.pi / 2, abs_tol=1e-9)


def test_noise_is_zero_mean_with_expected_std():
    odo = NoisyOdometry(lin_noise=0.02, ang_noise=0.03, ang_bias=0.0, rng=random.Random(1))
    vs = [odo.noisy_twist(0.1, 0.5)[0] for _ in range(20000)]
    mean = sum(vs) / len(vs)
    std = math.sqrt(sum((v - mean) ** 2 for v in vs) / len(vs))
    assert math.isclose(mean, 0.1, abs_tol=2e-4)
    assert math.isclose(std, 0.1 * 0.02, rel_tol=0.05)


def test_angular_bias_curves_a_straight_drive():
    odo = NoisyOdometry(lin_noise=0.0, ang_noise=0.0, ang_bias=0.01, rng=random.Random(0))
    for _ in range(100):
        pose = odo.step(v=0.1, w=0.0, dt=0.1)
    assert math.isclose(pose.yaw, 0.1, abs_tol=1e-9)


def test_covariance_is_positive_and_grows_with_noise_settings():
    small = NoisyOdometry(0.01, 0.01, 0.0).twist_covariance(0.1, 0.0)
    large = NoisyOdometry(0.05, 0.05, 0.0).twist_covariance(0.1, 0.0)
    assert small["vx"] > 0 and small["wz"] > 0
    assert large["vx"] > small["vx"] and large["wz"] > small["wz"]
