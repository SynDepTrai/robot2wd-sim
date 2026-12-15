"""Nav2 phải khởi động được mà không cần người dùng đặt pose ban đầu kịp lúc (module riêng: cần sim riêng)."""
import os
import signal
import subprocess
import time

import rclpy
from rclpy.parameter import Parameter

from conftest import MAP


def test_nav_stack_comes_up_without_manual_initial_pose(sim):
    """Regression: AMCL phải có pose ban đầu mặc định, nếu không TF map->odom không tồn tại và Nav2 bring-up thoát hẳn
    (trên robot thật người dùng đặt pose bằng RViz sau vài giây, quá muộn)."""
    from rclpy.time import Time
    from tf2_ros import Buffer, TransformListener
    nav = subprocess.Popen(["ros2", "launch", "robot2wd_bringup", "nav.launch.py", f"map:={MAP}"],
                           stdout=open("/tmp/robot2wd_nav_noinit.log", "w"), stderr=subprocess.STDOUT,
                           start_new_session=True)
    node = rclpy.create_node("tf_probe", parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)])
    try:
        buf = Buffer()
        TransformListener(buf, node)
        end = time.time() + 60
        ok = False
        while time.time() < end and not ok:
            rclpy.spin_once(node, timeout_sec=0.2)
            ok = buf.can_transform("map", "odom", Time())
        assert ok, "không có TF map->odom sau 60 s khi chưa đặt pose ban đầu"
    finally:
        node.destroy_node()
        os.killpg(os.getpgid(nav.pid), signal.SIGINT)
        try:
            nav.wait(timeout=30)
        except subprocess.TimeoutExpired:
            os.killpg(os.getpgid(nav.pid), signal.SIGKILL)
        subprocess.run(["pkill", "-KILL", "-f", "robot_localization/ekf_node"], check=False)
