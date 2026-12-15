import math

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, LaserScan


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
    assert dist / dt <= 0.15, (dist, dt)
    assert dist / dt >= 0.10  # vẫn chạy được, chỉ bị kẹp ở 0,14
