"""Tích hợp: node patrol chạy trên Nav2 trong sim; điểm nằm trong hộp bị bỏ qua, các điểm còn lại vẫn xong."""
import re
import subprocess

WAYPOINTS = """waypoints:
  - {name: goc_dong_bac, x: 2.0, y: 2.0, yaw: 0.0}
  - {name: trong_hop_a, x: 1.5, y: 1.0, yaw: 0.0}
  - {name: goc_tay_bac, x: -2.0, y: 2.0, yaw: 3.14159}
"""


def test_patrol_skips_failed_point(navigator, tmp_path):
    wp = tmp_path / "wp.yaml"
    wp.write_text(WAYPOINTS, encoding="utf-8")
    r = subprocess.run(["ros2", "run", "robot2wd_apps", "patrol", "--ros-args",
                        "-p", f"waypoints:={wp}", "-p", "loops:=1", "-p", "use_sim_time:=true"],
                       capture_output=True, text=True, timeout=600)
    assert r.returncode == 0, r.stdout + r.stderr
    got = dict(re.findall(r"PATROL_RESULT name=(\S+) loop=1 ok=(True|False)", r.stdout + r.stderr))
    assert got == {"goc_dong_bac": "True", "trong_hop_a": "False", "goc_tay_bac": "True"}, got
