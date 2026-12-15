"""Fixture dùng chung: chạy sim headless một lần cho cả phiên test."""
import os
import signal
import subprocess
import time

import pytest
import rclpy
from rclpy.node import Node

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
    subprocess.run(["pkill", "-KILL", "-f", "gz sim -"], check=False)  # gz sim bỏ qua SIGTERM


@pytest.fixture()
def probe(sim):
    node = Probe()
    yield node
    node.destroy_node()
