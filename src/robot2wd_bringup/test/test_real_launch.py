"""Launch cho robot thật: đúng tham số, thời gian thật, không kéo theo Gazebo."""
import os
import re
import subprocess

from ament_index_python.packages import get_package_share_directory

LAUNCH = os.path.join(get_package_share_directory("robot2wd_bringup"), "launch", "real.launch.py")


def _show_args():
    r = subprocess.run(["ros2", "launch", "robot2wd_bringup", "real.launch.py", "--show-args"],
                       capture_output=True, text=True, timeout=60)
    return r.returncode, r.stdout + r.stderr


def test_real_launch_args():
    code, out = _show_args()
    assert code == 0, out
    for arg in ("mode", "serial_port", "lidar_port", "map", "use_sim_time"):
        assert f"'{arg}'" in out, f"thiếu argument {arg}"


def test_real_launch_defaults_to_real_time():
    _, out = _show_args()
    assert re.search(r"'use_sim_time':.*?\(default: 'false'\)", out, re.S), out


def test_real_launch_has_no_gazebo():
    text = open(LAUNCH, encoding="utf-8").read().lower()
    for banned in ("ros_gz", "gazebo", "gz sim", "sim.launch.py", "odom_noise"):
        assert banned not in text, f"real.launch.py không được chứa '{banned}'"


def test_real_launch_rejects_unknown_mode():
    r = subprocess.run(["ros2", "launch", "robot2wd_bringup", "real.launch.py", "mode:=foo"],
                       capture_output=True, text=True, timeout=60)
    out = r.stdout + r.stderr
    assert r.returncode != 0
    assert "mode phải là" in out
    assert "process started" not in out  # chưa node nào được khởi động


def test_lidar_uses_the_devices_typical_scan_mode():
    """sllidar_node dừng quét nếu scan_mode không có trong danh sách của thiết bị; launch A1 chính thức không truyền scan_mode."""
    text = open(LAUNCH, encoding="utf-8").read()
    assert "Sensitivity" not in text and '"scan_mode"' not in text


def test_micro_ros_agent_baud_matches_firmware():
    """linorobot2_hardware: Serial.begin(921600); linorobot2 chạy agent với --baudrate 921600."""
    _, out = _show_args()
    assert re.search(r"'micro_ros_baudrate':.*?\(default: '921600'\)", out, re.S), out
    assert "--baudrate" in open(LAUNCH, encoding="utf-8").read()


def test_huskylens_can_be_enabled_on_the_real_robot():
    _, out = _show_args()
    assert re.search(r"'huskylens':.*?\(default: 'false'\)", out, re.S), out
    text = open(LAUNCH, encoding="utf-8").read()
    assert 'package="robot2wd_vision", executable="huskylens_node"' in text and "huskylens_sim" not in text


def test_sim_launch_offers_the_simulated_huskylens():
    r = subprocess.run(["ros2", "launch", "robot2wd_bringup", "sim.launch.py", "--show-args"],
                       capture_output=True, text=True, timeout=60)
    assert re.search(r"'huskylens':.*?\(default: 'false'\)", r.stdout, re.S), r.stdout
    sim = os.path.join(get_package_share_directory("robot2wd_bringup"), "launch", "sim.launch.py")
    assert 'executable="huskylens_sim"' in open(sim, encoding="utf-8").read()
