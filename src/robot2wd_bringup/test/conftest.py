"""Fixture dùng chung: chạy sim headless một lần cho cả phiên test."""
import os
import signal
import subprocess
import time

import math

import pytest
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator
from rclpy.node import Node
from rclpy.parameter import Parameter

os.environ.setdefault("ROS_DOMAIN_ID", "42")
os.environ["LIBGL_ALWAYS_SOFTWARE"] = "1"


class Probe(Node):
    """Node thu thập thông điệp theo tên topic."""

    def __init__(self):
        super().__init__("test_probe", parameter_overrides=[])
        self.msgs = {}

    def watch(self, topic, msg_type, qos=10):
        self.msgs[topic] = []
        self.create_subscription(msg_type, topic, lambda m, t=topic: self.msgs[t].append(m), qos)

    def spin_until(self, predicate, timeout):
        end = time.time() + timeout
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.1)
            if predicate():
                return True
        return False


def _wait_for_clock(proc, timeout=90):
    """Chỉ trả quyền khi sim thực sự phát /clock; sim chưa sẵn sàng thì mọi test sau sẽ thất bại khó hiểu."""
    from rosgraph_msgs.msg import Clock
    node = rclpy.create_node("sim_ready_probe")
    got = []
    node.create_subscription(Clock, "/clock", got.append, 10)
    end = time.time() + timeout
    while not got and time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.2)
    node.destroy_node()
    if not got:
        os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
        subprocess.run(["pkill", "-KILL", "-f", "^gz sim .*robot2wd_bringup/worlds/"], check=False)
        rclpy.shutdown()
        pytest.fail(f"sim không phát /clock sau {timeout}s (xem /tmp/robot2wd_sim_test.log)")


@pytest.fixture(scope="module")
def sim():
    stale = subprocess.run(["pgrep", "-af", "lib/robot2wd_bringup/odom_noise|ekf_node.*robot2wd_bringup|^gz sim .*robot2wd_bringup/worlds/"],
                           capture_output=True, text=True).stdout.strip()
    if stale:
        pytest.exit(f"Còn tiến trình ROS/Gazebo cũ đang chạy, dừng chúng trước khi test:\n{stale}", returncode=2)
    proc = subprocess.Popen(
        ["ros2", "launch", "robot2wd_bringup", "sim.launch.py", "headless:=true"],
        stdout=open("/tmp/robot2wd_sim_test.log", "w"), stderr=subprocess.STDOUT,
        start_new_session=True,
    )
    rclpy.init()
    _wait_for_clock(proc)
    yield proc
    rclpy.shutdown()
    os.killpg(os.getpgid(proc.pid), signal.SIGINT)
    try:
        proc.wait(timeout=20)
    except subprocess.TimeoutExpired:
        os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
    subprocess.run(["pkill", "-KILL", "-f", "^gz sim .*robot2wd_bringup/worlds/"], check=False)  # gz sim bỏ qua SIGTERM
    time.sleep(5)  # để thông tin khám phá của Gazebo/DDS về sim cũ hết hạn trước khi module sau dựng sim mới


@pytest.fixture()
def probe(sim):
    node = Probe()
    yield node
    node.destroy_node()


MAP = os.path.join(get_package_share_directory("robot2wd_bringup"), "maps", "room.yaml")


def stop_nav(proc):
    os.killpg(os.getpgid(proc.pid), signal.SIGINT)
    try:
        proc.wait(timeout=30)
    except subprocess.TimeoutExpired:
        os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
    subprocess.run(["pkill", "-KILL", "-f", "ekf_node.*robot2wd_bringup"], check=False)  # chỉ EKF của dự án này


def start_nav(*extra, log, attempts=3, ready_timeout=60):
    """Khởi động nav.launch.py và chờ lifecycle_manager_localization báo active; không được thì dừng rồi thử lại.

    Khi CPU bận, phản hồi dịch vụ lifecycle (`map_server/change_state`) đôi khi bị mất lúc khởi động (cảnh báo
    "failed to send response ... timeout"); lifecycle manager khi đó chờ mãi và AMCL không bao giờ lên. Đây là lỗi
    khám phá DDS/Nav2, không phải logic của dự án, nên test thử lại thay vì thất bại ngẫu nhiên.
    """
    for attempt in range(1, attempts + 1):
        proc = subprocess.Popen(["ros2", "launch", "robot2wd_bringup", "nav.launch.py", f"map:={MAP}", "use_sim_time:=true", *extra],
                                stdout=open(log, "w"), stderr=subprocess.STDOUT, start_new_session=True)
        end = time.time() + ready_timeout
        while time.time() < end:
            text = open(log, encoding="utf-8", errors="replace").read()
            if any("lifecycle_manager_localization" in l and "Managed nodes are active" in l for l in text.splitlines()):
                return proc
            time.sleep(1)
        stop_nav(proc)
    pytest.fail(f"Nav2 không bring-up được sau {attempts} lần thử (xem {log})")


def wait_nav2_active(nav, limit_s=240):
    """waitUntilNav2Active không có timeout: bọc bằng SIGALRM để lỗi bring-up báo ra thay vì treo cả phiên test."""
    def _expired(*_):
        raise TimeoutError(f"Nav2 chưa active sau {limit_s}s (xem /tmp/robot2wd_nav_test.log)")
    old = signal.signal(signal.SIGALRM, _expired)
    signal.alarm(limit_s)
    try:
        nav.waitUntilNav2Active()
    finally:
        signal.alarm(0)
        signal.signal(signal.SIGALRM, old)


def make_pose(x, y, yaw):
    p = PoseStamped()
    p.header.frame_id = "map"
    p.pose.position.x, p.pose.position.y = x, y
    p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return p


@pytest.fixture(scope="module")
def navigator(sim):
    nav = start_nav("set_initial_pose:=true", log="/tmp/robot2wd_nav_test.log")
    n = BasicNavigator()
    n.set_parameters([Parameter("use_sim_time", Parameter.Type.BOOL, True)])
    n.setInitialPose(make_pose(0.0, 0.0, 0.0))
    wait_nav2_active(n)
    yield n
    n.destroy_node()
    stop_nav(nav)




def pytest_collection_modifyitems(items):
    """Test dùng fixture mô phỏng (sim, probe, navigator, slam_map đều phụ thuộc `sim`) được gắn nhãn `sim`.
    CI (không có Gazebo) chạy `pytest -m "not sim"`."""
    for item in items:
        if "sim" in getattr(item, "fixturenames", ()):
            item.add_marker(pytest.mark.sim)


def place_robot(x=0.0, y=0.0, yaw=0.0):
    """Đặt lại robot trong Gazebo (dịch vụ set_pose của world room)."""
    req = (f'name: "robot2wd", position: {{x: {x}, y: {y}, z: 0.02}}, '
           f'orientation: {{z: {math.sin(yaw / 2)}, w: {math.cos(yaw / 2)}}}')
    r = subprocess.run(["gz", "service", "-s", "/world/room/set_pose", "--reqtype", "gz.msgs.Pose",
                        "--reptype", "gz.msgs.Boolean", "--timeout", "3000", "--req", req],
                       capture_output=True, text=True, timeout=30)
    assert "true" in r.stdout, r.stdout + r.stderr
