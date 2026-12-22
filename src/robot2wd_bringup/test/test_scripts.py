"""Script người dùng chạy trực tiếp: phải chạy được trên Pi 4 (arm64) và phải kết thúc rõ ràng khi sim không chạy."""
import os
import re
import subprocess
import sys

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
EXPLORE = os.path.join(REPO, "src", "robot2wd_bringup", "scripts", "explore_and_save_map.py")


def test_setup_script_is_not_hard_coded_to_amd64():
    """I6 (review): README nói chạy được trên Pi 4; apt bỏ qua nguồn arch=amd64 trên arm64."""
    for name in ("setup_sim_env.sh", "setup_robot.sh", "ros_apt_repo.sh"):
        assert "arch=amd64" not in open(os.path.join(REPO, "scripts", name), encoding="utf-8").read(), name
    assert "dpkg --print-architecture" in open(os.path.join(REPO, "scripts", "ros_apt_repo.sh"), encoding="utf-8").read()
    for name in ("setup_sim_env.sh", "setup_robot.sh"):
        assert "add_ros_apt_repo" in open(os.path.join(REPO, "scripts", name), encoding="utf-8").read(), name


def test_explore_script_ends_clearly_when_sim_is_not_running(tmp_path):
    """I7 (review): hết thời gian chờ phải tính bằng đồng hồ thật, không phải đồng hồ sim (đứng im khi không có /clock)."""
    r = subprocess.run([sys.executable, EXPLORE, "--out", str(tmp_path / "m"), "--ready-timeout", "3"],
                       capture_output=True, text=True, timeout=40)
    assert r.returncode == 1 and "LỖI" in r.stderr, r.stderr[-300:]


def test_robot_setup_installs_what_real_launch_needs_and_no_simulator():
    """real.launch.py cần micro_ros_agent và sllidar_ros2 (Jazzy không có gói apt) nhưng không cần Gazebo trên Pi."""
    text = open(os.path.join(REPO, "scripts", "setup_robot.sh"), encoding="utf-8").read()
    code = "\n".join(l.split("#")[0] for l in text.splitlines())  # bỏ chú thích (có giải thích vì sao không cài Gazebo)
    for needed in ("micro_ros_setup", "create_agent_ws.sh", "build_agent.sh", "sllidar_ros2", "99-robot2wd.rules"):
        assert needed in code, needed
    for banned in ("ros-gz", "gz-", "gazebo", "xvfb"):
        assert banned not in code.lower(), banned


def test_udev_rules_name_pico_and_lidar_adapter():
    text = open(os.path.join(REPO, "scripts", "udev", "99-robot2wd.rules"), encoding="utf-8").read()
    assert 'ATTRS{idVendor}=="2e8a"' in text and "robot2wd_pico" in text          # Raspberry Pi Pico
    assert 'ATTRS{idVendor}=="10c4"' in text and 'ATTRS{idProduct}=="ea60"' in text  # CP2102 của bộ chuyển A1M8
    assert "robot2wd_lidar" in text


def test_udev_separates_huskylens_from_lidar_by_serial():
    """HuskyLens và bộ chuyển của A1M8 cùng 10c4:ea60: mỗi thiết bị chỉ được khớp đúng một luật."""
    text = open(os.path.join(REPO, "scripts", "udev", "99-robot2wd.rules"), encoding="utf-8").read()
    rules = {re.search(r'SYMLINK\+="(\w+)"', l).group(1): re.findall(r'ATTRS\{serial\}(==|!=)"(\w+)"', l)
             for l in text.splitlines() if l.startswith("SUBSYSTEM")}
    (op_h, serial_h), = rules["robot2wd_huskylens"]
    (op_l, serial_l), = rules["robot2wd_lidar"]
    assert op_h == "==" and op_l == "!=" and serial_h == serial_l


def test_robot_setup_does_not_rebuild_third_party_with_symlinks():
    """colcon báo 'existing path cannot be removed' khi build --symlink-install đè lên micro_ros_msgs đã build thường."""
    text = open(os.path.join(REPO, "scripts", "setup_robot.sh"), encoding="utf-8").read()
    for line in text.splitlines():
        if line.strip().startswith("colcon build") and "--symlink-install" in line:
            assert "--packages-select robot2wd_description robot2wd_bringup robot2wd_apps robot2wd_vision" in line, line
