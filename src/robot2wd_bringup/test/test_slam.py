"""Tích hợp: sim + EKF + slam_toolbox, robot chạy một vòng rồi lưu map; kiểm tra chất lượng map."""
import math
import os
import signal
import subprocess

import numpy as np
import pytest
import yaml

ROOM_FLOOR_M2 = 6.0 * 6.0 - 3 * 0.4 * 0.4  # phòng 6x6 m trừ 3 hộp
BOXES = {"box_a": (1.5, 1.0), "box_b": (-1.2, -1.0), "box_c": (0.8, -1.8)}
BOX_HALF = 0.2


def _read_pgm(path):
    with open(path, "rb") as f:
        assert f.readline().strip() == b"P5"
        line = f.readline()
        while line.startswith(b"#"):
            line = f.readline()
        w, h = (int(v) for v in line.split())
        f.readline()  # maxval
        return np.frombuffer(f.read(), dtype=np.uint8).reshape(h, w)


@pytest.fixture(scope="module")
def slam_map(sim, tmp_path_factory):
    out = tmp_path_factory.mktemp("maps") / "room"
    slam = subprocess.Popen(["ros2", "launch", "robot2wd_bringup", "slam.launch.py", "use_sim_time:=true"],
                            stdout=open("/tmp/robot2wd_slam_test.log", "w"), stderr=subprocess.STDOUT,
                            start_new_session=True)
    try:
        explore = subprocess.run(["python3", os.path.join(os.path.dirname(__file__), "..", "scripts", "explore_and_save_map.py"),
                                  "--out", str(out)], timeout=900)
        assert explore.returncode == 0
    finally:
        os.killpg(os.getpgid(slam.pid), signal.SIGINT)
        slam.wait(timeout=30)
    return str(out)


def test_map_files_exist(slam_map):
    assert os.path.exists(slam_map + ".yaml") and os.path.exists(slam_map + ".pgm")


def test_map_covers_most_of_room(slam_map):
    meta = yaml.safe_load(open(slam_map + ".yaml"))
    img = _read_pgm(slam_map + ".pgm")
    known = np.count_nonzero(img != 205)  # 205 = chưa biết
    free = np.count_nonzero(img >= 250)
    area = free * meta["resolution"] ** 2
    assert known > 0 and area >= 0.7 * ROOM_FLOOR_M2, (area, ROOM_FLOOR_M2)


def test_boxes_are_in_the_right_place(slam_map):
    meta = yaml.safe_load(open(slam_map + ".yaml"))
    img = _read_pgm(slam_map + ".pgm")
    res, (ox, oy, _) = meta["resolution"], meta["origin"]
    ys, xs = np.nonzero(img <= 50)  # ô bị chiếm
    wx = ox + (xs + 0.5) * res
    wy = oy + (img.shape[0] - ys - 0.5) * res
    for name, (bx, by) in BOXES.items():
        near = (np.abs(wx - bx) < 0.6) & (np.abs(wy - by) < 0.6)
        assert near.sum() >= 8, f"{name}: quá ít ô bị chiếm ({near.sum()})"
        dx = np.maximum(np.abs(wx[near] - bx) - BOX_HALF, 0.0)
        dy = np.maximum(np.abs(wy[near] - by) - BOX_HALF, 0.0)
        dist_to_outline = np.hypot(dx, dy)
        assert dist_to_outline.max() <= 0.15, f"{name}: ô lệch {dist_to_outline.max():.2f} m khỏi viền hộp"
