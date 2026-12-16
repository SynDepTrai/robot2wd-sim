"""Tích hợp: Nav2 + HuskyLens mô phỏng + patrol có xác nhận trạm bằng tag (tag ở config/station_tags_sim.yaml)."""
import os
import re
import signal
import subprocess

WAYPOINTS = """waypoints:
  - {name: tram_1, x: 2.35, y: -0.5, yaw: 0.0, tag: 1}
  - {name: tram_2, x: -2.0, y: 2.35, yaw: 1.5708, tag: 2}
  - {name: sai_tram, x: 2.35, y: -0.5, yaw: 0.0, tag: 3}
"""


def test_patrol_confirms_the_right_stations_and_flags_the_wrong_one(navigator, tmp_path):
    lens = subprocess.Popen(["ros2", "run", "robot2wd_vision", "huskylens_sim", "--ros-args", "-p", "use_sim_time:=true"],
                            stdout=open("/tmp/robot2wd_huskylens_sim.log", "w"), stderr=subprocess.STDOUT,
                            start_new_session=True)
    try:
        wp = tmp_path / "wp.yaml"
        wp.write_text(WAYPOINTS, encoding="utf-8")
        r = subprocess.run(["ros2", "run", "robot2wd_apps", "patrol", "--ros-args", "-p", f"waypoints:={wp}",
                            "-p", "use_sim_time:=true"], capture_output=True, text=True, timeout=900)
    finally:
        os.killpg(os.getpgid(lens.pid), signal.SIGINT)
        lens.wait(timeout=20)
    out = r.stdout + r.stderr
    assert r.returncode == 0, out[-1500:]
    got = dict(re.findall(r"PATROL_RESULT name=(\S+) loop=1 ok=\S+ tag=(\S+)", out))
    assert got == {"tram_1": "confirmed", "tram_2": "confirmed", "sai_tram": "wrong:1"}, (got, out[-1500:])
    aligned = [int(e) for e in re.findall(r"TAG_ALIGN id=\d+ err_px=(-?\d+)\n", out)]
    assert len(aligned) == 2 and all(abs(e) <= 8 for e in aligned), out[-1500:]
