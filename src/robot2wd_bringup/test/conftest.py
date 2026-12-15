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


@pytest.fixture(scope="module")
def sim():
    stale = subprocess.run(["pgrep", "-af", "lib/robot2wd_bringup/odom_noise|robot_localization/ekf_node|ros_gz_bridge/parameter_bridge|^gz sim "],
                           capture_output=True, text=True).stdout.strip()
    if stale:
        pytest.exit(f"Còn tiến trình ROS/Gazebo cũ đang chạy, dừng chúng trước khi test:\n{stale}", returncode=2)
    proc = subprocess.Popen(
        ["ros2", "launch", "robot2wd_bringup", "sim.launch.py", "headless:=true"],
        stdout=open("/tmp/robot2wd_sim_test.log", "w"), stderr=subprocess.STDOUT,
        start_new_session=True,
    )
    rclpy.init()
    yield proc
    rclpy.shutdown()
    os.killpg(os.getpgid(proc.pid), signal.SIGINT)
    try:
        proc.wait(timeout=20)
    except subprocess.TimeoutExpired:
        os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
    subprocess.run(["pkill", "-KILL", "-f", "^gz sim "], check=False)  # gz sim bỏ qua SIGTERM


@pytest.fixture()
def probe(sim):
    node = Probe()
    yield node
    node.destroy_node()


MAP = os.path.join(get_package_share_directory("robot2wd_bringup"), "maps", "room.yaml")


def make_pose(x, y, yaw):
    p = PoseStamped()
    p.header.frame_id = "map"
    p.pose.position.x, p.pose.position.y = x, y
    p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return p


@pytest.fixture(scope="module")
def navigator(sim):
    nav = subprocess.Popen(["ros2", "launch", "robot2wd_bringup", "nav.launch.py", f"map:={MAP}"],
                           stdout=open("/tmp/robot2wd_nav_test.log", "w"), stderr=subprocess.STDOUT,
                           start_new_session=True)
    n = BasicNavigator()
    n.set_parameters([Parameter("use_sim_time", Parameter.Type.BOOL, True)])
    n.setInitialPose(make_pose(0.0, 0.0, 0.0))
    n.waitUntilNav2Active()
    yield n
    n.destroy_node()
    os.killpg(os.getpgid(nav.pid), signal.SIGINT)
    try:
        nav.wait(timeout=30)
    except subprocess.TimeoutExpired:
        os.killpg(os.getpgid(nav.pid), signal.SIGKILL)


