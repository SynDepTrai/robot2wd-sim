"""rviz.launch.py cho laptop: mở RViz với cấu hình của Nav2 (2D Pose Estimate, Nav2 Goal, /scan, map, costmap)."""
import os
import re
import shutil
import subprocess

import pytest


def test_rviz_launch_args():
    r = subprocess.run(["ros2", "launch", "robot2wd_bringup", "rviz.launch.py", "--show-args"],
                       capture_output=True, text=True, timeout=60)
    assert r.returncode == 0, r.stderr[-400:]
    assert re.search(r"'use_sim_time':.*?\(default: 'false'\)", r.stdout, re.S), r.stdout


@pytest.mark.skipif(not shutil.which("rviz2") or not shutil.which("xvfb-run"), reason="cần rviz2 và xvfb-run")
def test_rviz_starts_with_the_config():
    """Khởi động RViz thật trong màn hình ảo 15 s: không được thoát sớm hay báo lỗi nạp cấu hình."""
    cmd = "timeout 15 xvfb-run -a ros2 launch robot2wd_bringup rviz.launch.py"
    r = subprocess.run(cmd, shell=True, capture_output=True, text=True, timeout=60,
                       env={**os.environ, "LIBGL_ALWAYS_SOFTWARE": "1"})
    out = r.stdout + r.stderr
    assert "process has died" not in out, out[-800:]
    assert "Failed to load" not in out and "Could not find" not in out, out[-800:]
