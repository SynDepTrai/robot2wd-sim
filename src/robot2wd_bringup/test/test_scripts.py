"""Script người dùng chạy trực tiếp: phải chạy được trên Pi 4 (arm64) và phải kết thúc rõ ràng khi sim không chạy."""
import os
import subprocess
import sys

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
EXPLORE = os.path.join(REPO, "src", "robot2wd_bringup", "scripts", "explore_and_save_map.py")


def test_setup_script_is_not_hard_coded_to_amd64():
    """I6 (review): README nói chạy được trên Pi 4; apt bỏ qua nguồn arch=amd64 trên arm64."""
    text = open(os.path.join(REPO, "scripts", "setup_sim_env.sh"), encoding="utf-8").read()
    assert "arch=amd64" not in text
    assert "dpkg --print-architecture" in text


def test_explore_script_ends_clearly_when_sim_is_not_running(tmp_path):
    """I7 (review): hết thời gian chờ phải tính bằng đồng hồ thật, không phải đồng hồ sim (đứng im khi không có /clock)."""
    r = subprocess.run([sys.executable, EXPLORE, "--out", str(tmp_path / "m"), "--ready-timeout", "3"],
                       capture_output=True, text=True, timeout=40)
    assert r.returncode == 1 and "LỖI" in r.stderr, r.stderr[-300:]
