import math

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import pytest
from sensor_msgs.msg import Imu, LaserScan

from conftest import place_robot


@pytest.fixture(autouse=True)
def robot_at_origin(sim):
    """Mỗi test bắt đầu với robot đứng yên ở gốc phòng, không phụ thuộc test chạy trước."""
    place_robot(0.0, 0.0, 0.0)
    yield


def _stamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def _drive(probe, linear, angular, sim_seconds):
    """Gửi cmd_vel cho đến khi odom (theo đồng hồ mô phỏng) trôi qua sim_seconds. Trả về (odom_đầu, odom_cuối)."""
    pub = probe.create_publisher(Twist, "/cmd_vel", 10)
    odom = probe.msgs["/odom/unfiltered"]
    assert probe.spin_until(lambda: len(odom) > 0, 60), "không có odom"
    cmd = Twist()
    cmd.linear.x, cmd.angular.z = linear, angular
    start = odom[-1]
    t0 = _stamp(start)
    end = lambda: _stamp(odom[-1]) - t0 >= sim_seconds
    while not end():
        pub.publish(cmd)
        probe.spin_until(end, 0.05)
    first_moving = odom[-1]
    pub.publish(Twist())
    return start, first_moving


def test_sim_publishes_sensors(probe):
    probe.watch("/scan", LaserScan)
    probe.watch("/imu/data", Imu)
    probe.watch("/odom/unfiltered", Odometry)
    ok = probe.spin_until(lambda: all(len(v) >= 1 for v in probe.msgs.values()), 90)
    assert ok, {k: len(v) for k, v in probe.msgs.items()}
    scan = probe.msgs["/scan"][0]
    # LaserScan dùng float32 nên so sánh có dung sai
    assert math.isclose(scan.range_max, 12.0, abs_tol=1e-5) and math.isclose(scan.range_min, 0.15, abs_tol=1e-5)
    assert scan.header.frame_id == "laser"
    assert probe.msgs["/imu/data"][0].header.frame_id == "imu_link"


def test_odom_matches_cmd(probe):
    probe.watch("/odom/unfiltered", Odometry)
    start, end = _drive(probe, 0.10, 0.0, 5.0)
    dt = _stamp(end) - _stamp(start)
    dist = math.hypot(end.pose.pose.position.x - start.pose.pose.position.x,
                      end.pose.pose.position.y - start.pose.pose.position.y)
    assert abs(dist / dt - 0.10) < 0.01, (dist, dt)


def test_cmd_vel_clamped(probe):
    probe.watch("/odom/unfiltered", Odometry)
    start, end = _drive(probe, 1.0, 0.0, 3.0)
    dt = _stamp(end) - _stamp(start)
    dist = math.hypot(end.pose.pose.position.x - start.pose.pose.position.x,
                      end.pose.pose.position.y - start.pose.pose.position.y)
    assert dist / dt <= 0.265, (dist, dt)
    assert dist / dt >= 0.18  # vẫn chạy được, chỉ bị kẹp ở 0,25


def test_scan_sees_room_not_own_body(probe):
    """Regression: LiDAR đặt trong khối khung thì mọi tia trúng thân robot (range ~0)."""
    probe.watch("/scan", LaserScan)
    assert probe.spin_until(lambda: len(probe.msgs["/scan"]) >= 2, 60)
    scan = probe.msgs["/scan"][-1]
    valid = [r for r in scan.ranges if math.isfinite(r) and r >= scan.range_min]
    assert len(valid) >= 0.9 * len(scan.ranges), f"chỉ {len(valid)}/{len(scan.ranges)} tia hợp lệ"
    # Robot ở gốc phòng 6x6 m (fixture robot_at_origin): hộp gần nhất cách ~1,5 m, tường 3 m. Tia < 1 m nghĩa là
    # LiDAR thấy chính thân robot (hoặc robot không ở vị trí mong đợi).
    assert min(valid) > 1.0, f"tia gần nhất {min(valid):.2f} m: LiDAR đang thấy thân robot"


def test_robot_stays_level_after_driving_and_braking(probe):
    """Regression: trọng tâm trùng trục bánh khiến robot ngửa ra sau khi phanh (LiDAR nghiêng, SLAM hỏng)."""
    probe.watch("/imu/data", Imu)
    probe.watch("/odom/unfiltered", Odometry)
    _drive(probe, 0.25, 0.0, 5.0)  # chạy rồi _drive tự phát lệnh dừng
    probe.msgs["/imu/data"].clear()
    probe.spin_until(lambda: len(probe.msgs["/imu/data"]) >= 100, 30)  # ~2 s sau khi dừng
    imus = probe.msgs["/imu/data"][-100:]
    ax = sum(m.linear_acceleration.x for m in imus) / len(imus)
    ay = sum(m.linear_acceleration.y for m in imus) / len(imus)
    az = sum(m.linear_acceleration.z for m in imus) / len(imus)
    fwd, left = ay, -ax  # cảm biến gắn +Y về trước, +X sang phải
    pitch = math.degrees(math.atan2(-fwd, math.hypot(left, az)))
    roll = math.degrees(math.atan2(left, az))
    assert abs(pitch) < 3.0 and abs(roll) < 3.0, f"pitch={pitch:.1f}° roll={roll:.1f}°"


def test_ground_truth_pose_tracks_real_motion(probe):
    """Phục vụ đánh giá: /ground_truth/pose phải cho vị trí thật của robot trong Gazebo."""
    from geometry_msgs.msg import PoseStamped
    probe.watch("/ground_truth/pose", PoseStamped)
    probe.watch("/odom/unfiltered", Odometry)
    truth = probe.msgs["/ground_truth/pose"]
    assert probe.spin_until(lambda: len(truth) > 0, 60), "không có /ground_truth/pose"
    x0, y0 = truth[-1].pose.position.x, truth[-1].pose.position.y
    _drive(probe, 0.10, 0.0, 5.0)
    probe.spin_until(lambda: False, 1.0)
    x1, y1 = truth[-1].pose.position.x, truth[-1].pose.position.y
    assert abs(math.hypot(x1 - x0, y1 - y0) - 0.5) < 0.06


def _drive_measure_truth(probe, linear, angular, sim_seconds):
    from geometry_msgs.msg import PoseStamped
    probe.watch("/ground_truth/pose", PoseStamped)
    probe.watch("/odom/unfiltered", Odometry)
    truth = probe.msgs["/ground_truth/pose"]
    odom = probe.msgs["/odom/unfiltered"]
    assert probe.spin_until(lambda: len(truth) > 0 and len(odom) > 0, 60)
    pub = probe.create_publisher(Twist, "/cmd_vel", 10)
    cmd = Twist()
    cmd.linear.x, cmd.angular.z = linear, angular
    t_start, p_start = _stamp(odom[-1]), truth[-1]
    snapshot = None
    while _stamp(odom[-1]) - t_start < sim_seconds:
        pub.publish(cmd)
        probe.spin_until(lambda: False, 0.05)
        snapshot = (_stamp(odom[-1]), truth[-1])
    pub.publish(Twist())
    t_end, p_end = snapshot
    yaw = lambda m: math.atan2(2 * m.pose.orientation.w * m.pose.orientation.z, 1 - 2 * m.pose.orientation.z ** 2)
    # Thời gian lấy từ chính message vị trí thật (đồng hồ sim), không trộn với dấu thời gian odom: hai luồng lệch nhau
    # 1-2 khung (33-66 ms) làm tốc độ đo trên cửa sổ 1 s sai tới ~7% (từng làm test này thất bại ngẫu nhiên).
    dt = _stamp(p_end) - _stamp(p_start)
    dist = math.hypot(p_end.pose.position.x - p_start.pose.position.x, p_end.pose.position.y - p_start.pose.position.y)
    dyaw = math.atan2(math.sin(yaw(p_end) - yaw(p_start)), math.cos(yaw(p_end) - yaw(p_start)))
    return dist / dt, abs(dyaw) / dt


def test_angular_velocity_is_clamped_in_ground_truth(probe):
    """Review Focus #5: lệnh quay 3 rad/s không được làm robot THẬT quay nhanh hơn 1,0 rad/s."""
    _, rate = _drive_measure_truth(probe, 0.0, 3.0, 2.0)
    # Ngưỡng 1,2 chứ không 1,1: bánh rộng 3 cm nên điểm tiếp đất trong Gazebo có thể ở mép trong, khoảng cách bánh
    # hiệu dụng còn ~0,20 m thay vì 0,23 m, robot quay thật tới ~1,12 rad/s (đo lặp nhiều lần). Test nhằm bắt lỗi
    # KHÔNG kẹp tốc độ (lệnh 3 rad/s). Đột biến max_angular=3 vẫn làm test thất bại, nhưng ở cận dưới: bánh trượt nên
    # robot chỉ quay ~0,47 rad/s. Hai cận cùng nhau bắt được cả việc không kẹp lẫn mô hình bánh bất thường.
    assert 0.5 < rate <= 1.2, rate


def test_reverse_speed_is_clamped_in_ground_truth(probe):
    speed, _ = _drive_measure_truth(probe, -1.0, 0.0, 2.0)
    assert 0.14 < speed <= 0.265, speed


def test_forward_speed_is_clamped_in_ground_truth(probe):
    speed, _ = _drive_measure_truth(probe, 1.0, 0.0, 2.0)
    assert 0.14 < speed <= 0.265, speed


def test_stationary_gyro_shows_the_configured_bias(probe):
    """Robot đứng yên: trung bình vận tốc góc Z của IMU mô phỏng ≈ ±imu_gyro_bias (Gazebo chọn dấu ngẫu nhiên)."""
    from robot2wd_description.params import load_params
    bias = load_params().imu_gyro_bias
    probe.watch("/imu/data", Imu)
    probe.spin_until(lambda: False, 1.0)  # chờ robot dừng hẳn sau test trước
    probe.msgs["/imu/data"].clear()
    assert probe.spin_until(lambda: len(probe.msgs["/imu/data"]) >= 200, 30)
    mean = sum(m.angular_velocity.z for m in probe.msgs["/imu/data"]) / len(probe.msgs["/imu/data"])
    assert abs(abs(mean) - bias) < 0.0015, (mean, bias)


def test_combined_turn_is_limited_by_wheel_speed_like_the_firmware(probe):
    """v = 1,0 cùng w = 1,0 đòi bánh ngoài 1,115 m/s > 0,376 m/s của động cơ: wheel_limiter thu nhỏ cả hai còn 0,34;
    nếu không có nó, DiffDrive chỉ kẹp riêng v và robot vẫn quay ~1 rad/s."""
    speed, rate = _drive_measure_truth(probe, 1.0, 1.0, 2.0)
    assert 0.14 < speed <= 0.265 and 0.15 < rate < 0.6, (speed, rate)
