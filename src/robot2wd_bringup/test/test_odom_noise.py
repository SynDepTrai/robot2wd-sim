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


def test_published_twist_carries_the_noise_and_bias():
    """C1 (review): EKF fuses only the twist, so the noise/bias must be in the published twist, not only the pose."""
    from nav_msgs.msg import Odometry
    from robot2wd_bringup.odom_noise import noisy_message

    src = Odometry()
    src.header.stamp.sec = 5
    src.child_frame_id = "base_footprint"
    src.twist.twist.linear.x = 0.1
    src.twist.twist.angular.z = 0.0
    odo = NoisyOdometry(lin_noise=0.0, ang_noise=0.0, ang_bias=0.1, rng=random.Random(0))
    out = noisy_message(odo, src, dt=0.1)
    assert math.isclose(out.twist.twist.angular.z, 0.1, abs_tol=1e-12)   # bias đã vào twist
    assert math.isclose(out.twist.twist.linear.x, 0.1, abs_tol=1e-12)
    assert out.twist.covariance[35] > 0 and out.twist.covariance[0] > 0


def test_published_twist_is_noisy_when_noise_enabled():
    from nav_msgs.msg import Odometry
    from robot2wd_bringup.odom_noise import noisy_message

    src = Odometry()
    src.twist.twist.linear.x = 0.1
    odo = NoisyOdometry(lin_noise=0.05, ang_noise=0.0, ang_bias=0.0, rng=random.Random(2))
    vals = {round(noisy_message(odo, src, dt=0.1).twist.twist.linear.x, 6) for _ in range(20)}
    assert len(vals) > 10 and all(abs(v - 0.1) < 0.03 for v in vals)


def test_lateral_velocity_is_reported_as_known_zero():
    """vy của robot vi sai luôn 0: covariance nhỏ như TWIST_COV của firmware, để EKF dùng được ràng buộc này."""
    from nav_msgs.msg import Odometry
    from robot2wd_bringup.odom_noise import noisy_message

    out = noisy_message(NoisyOdometry(0.0, 0.0, 0.0), Odometry(), dt=0.1)
    assert out.twist.twist.linear.y == 0.0
    assert 0 < out.twist.covariance[7] <= 1e-3


def test_no_drift_while_standing_still():
    """Encoder thật không đếm khi bánh đứng yên: bias góc chỉ có khi robot chuyển động."""
    odo = NoisyOdometry(lin_noise=0.0, ang_noise=0.0, ang_bias=0.05, rng=random.Random(0))
    for _ in range(100):
        pose = odo.step(v=0.0, w=0.0, dt=0.1)
    assert pose.yaw == 0.0 and odo.last_twist == (0.0, 0.0)
