"""Khởi động Nav2 (module riêng: cần sim riêng).

Trên robot thật người dùng đặt pose ban đầu bằng RViz sau khi launch, có thể muộn hơn 60 s (review I3):
Nav2 phải chờ chứ không được thoát bring-up, và AMCL không được tự giả định robot đang ở gốc map.
"""
import os
import signal
import subprocess
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.parameter import Parameter
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

from conftest import MAP


def _launch_nav(*extra, log="/tmp/robot2wd_nav_startup.log"):
    return subprocess.Popen(["ros2", "launch", "robot2wd_bringup", "nav.launch.py", f"map:={MAP}", *extra],
                            stdout=open(log, "w"), stderr=subprocess.STDOUT, start_new_session=True)


def _stop(nav):
    os.killpg(os.getpgid(nav.pid), signal.SIGINT)
    try:
        nav.wait(timeout=30)
    except subprocess.TimeoutExpired:
        os.killpg(os.getpgid(nav.pid), signal.SIGKILL)
    subprocess.run(["pkill", "-KILL", "-f", "robot_localization/ekf_node"], check=False)


def _tf_probe():
    node = rclpy.create_node("tf_probe", parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)])
    buf = Buffer()
    TransformListener(buf, node)
    return node, buf


def _spin_until(node, cond, seconds):
    end = time.time() + seconds
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.2)
        if cond():
            return True
    return False


def _lifecycle_state(name):
    r = subprocess.run(["ros2", "lifecycle", "get", name], capture_output=True, text=True, timeout=30)
    return (r.stdout + r.stderr).strip()


def _param(node, name):
    r = subprocess.run(["ros2", "param", "get", node, name], capture_output=True, text=True, timeout=30)
    return (r.stdout + r.stderr).strip()


def test_set_initial_pose_argument_gives_map_frame_immediately(sim):
    nav = _launch_nav("set_initial_pose:=true")
    node, buf = _tf_probe()
    try:
        assert _spin_until(node, lambda: buf.can_transform("map", "odom", Time()), 60), \
            "set_initial_pose:=true nhưng không có TF map->odom"
        assert "True" in _param("/amcl", "set_initial_pose"), "tham số AMCL set_initial_pose không được bật"
    finally:
        node.destroy_node()
        _stop(nav)


def test_default_nav_waits_for_a_late_initial_pose_instead_of_aborting(sim):
    nav = _launch_nav(log="/tmp/robot2wd_nav_late_pose.log")
    node, buf = _tf_probe()
    pub = node.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
    try:
        # 75 s > 60 s: mốc mà trước đây costmap bỏ cuộc. Chưa có pose thì chưa có map->odom, nhưng Nav2 vẫn phải sống.
        assert not _spin_until(node, lambda: buf.can_transform("map", "odom", Time()), 75), \
            "AMCL tự giả định pose ban đầu trong khi người dùng chưa đặt"
        assert nav.poll() is None, "nav.launch.py đã thoát khi chưa có pose ban đầu"
        assert "False" in _param("/amcl", "set_initial_pose")
        assert "Aborting bringup" not in open("/tmp/robot2wd_nav_late_pose.log", encoding="utf-8").read()

        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = "map"
        msg.pose.pose.orientation.w = 1.0
        msg.pose.covariance[0] = msg.pose.covariance[7] = 0.05
        msg.pose.covariance[35] = 0.05

        def publish_and_check():
            pub.publish(msg)
            return buf.can_transform("map", "odom", Time())

        assert _spin_until(node, publish_and_check, 60), "đặt pose muộn nhưng vẫn không có TF map->odom"
        end = time.time() + 120
        state = ""
        while time.time() < end and "active" not in state:
            state = _lifecycle_state("/bt_navigator")
            time.sleep(2)
        assert "active" in state, f"bt_navigator không active sau khi đặt pose muộn: {state}"
    finally:
        node.destroy_node()
        _stop(nav)
