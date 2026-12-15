"""Tích hợp: sim + EKF + AMCL + Nav2 trên map phòng đã lưu."""
import math
import os
import re
import signal
import subprocess
import time

import pytest
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from rclpy.parameter import Parameter

MAP = os.path.join(get_package_share_directory("robot2wd_bringup"), "maps", "room.yaml")
# Hộp trong world: A(1.5,1.0) B(-1.2,-1.0) C(0.8,-1.8), mỗi hộp 0,4 x 0,4 m
GOALS = [(2.0, 2.0, 0.0), (-2.0, 1.0, math.pi / 2), (0.0, -2.4, math.pi)]


def true_pose():
    """Vị trí thật của robot trong Gazebo (không qua AMCL)."""
    out = subprocess.run(["gz", "topic", "-e", "-n", "1", "-t", "/world/room/pose/info"],
                         capture_output=True, text=True, timeout=30).stdout
    block = out.split('name: "robot2wd"')[1]
    x = float(re.search(r"x:\s*([-\d.e+]+)", block).group(1))
    y = float(re.search(r"y:\s*([-\d.e+]+)", block).group(1))
    return x, y


def _pose(x, y, yaw):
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
    n.setInitialPose(_pose(0.0, 0.0, 0.0))
    n.waitUntilNav2Active()
    yield n
    n.destroy_node()
    os.killpg(os.getpgid(nav.pid), signal.SIGINT)
    try:
        nav.wait(timeout=30)
    except subprocess.TimeoutExpired:
        os.killpg(os.getpgid(nav.pid), signal.SIGKILL)


def _run_goal(nav, goal, timeout=150):
    nav.goToPose(_pose(*goal))
    end = time.time() + timeout
    while not nav.isTaskComplete():
        assert time.time() < end, f"goal {goal} quá {timeout}s"
        time.sleep(0.5)
    return nav.getResult()


@pytest.mark.parametrize("goal", GOALS)
def test_reach_goal(navigator, goal):
    assert _run_goal(navigator, goal) == TaskResult.SUCCEEDED
    tx, ty = true_pose()
    err = math.hypot(tx - goal[0], ty - goal[1])
    assert err <= 0.25, f"sai số vị trí thật {err:.2f} m (AMCL cho phép lệch nhỏ)"


def test_unreachable_goal_fails_cleanly(navigator):
    """Đích nằm trong hộp A: planner phải báo thất bại, không treo."""
    assert _run_goal(navigator, (1.5, 1.0, 0.0), timeout=90) == TaskResult.FAILED


def test_missing_map_errors():
    for extra in ([], ["map:=/nonexistent/room.yaml"]):
        r = subprocess.run(["ros2", "launch", "robot2wd_bringup", "nav.launch.py", *extra],
                           capture_output=True, text=True, timeout=60)
        assert r.returncode != 0
        assert "map" in (r.stdout + r.stderr).lower()


def test_nav2_params_have_no_yaml_aliases():
    """Regression: rcl của ROS 2 không đọc được alias YAML (&id/*id) nên mọi node Nav2 sập khi khởi động."""
    path = os.path.join(get_package_share_directory("robot2wd_bringup"), "config", "nav2_params.yaml")
    text = open(path, encoding="utf-8").read()
    assert not re.search(r"(^|\s)[&*]id\d+", text), "nav2_params.yaml chứa alias YAML"
