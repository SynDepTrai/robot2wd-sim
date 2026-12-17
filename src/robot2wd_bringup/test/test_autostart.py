"""Tự khởi động robot khi bật Pi: dịch vụ systemd robot2wd + scripts/start_robot.sh (không cần systemd đang chạy)."""
import getpass
import os
import shutil
import subprocess

import pytest

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
INSTALL = os.path.join(REPO, "scripts", "install_autostart.sh")
START = os.path.join(REPO, "scripts", "start_robot.sh")


def _install(root, *args):
    return subprocess.run(["bash", INSTALL, "--root", str(root), *args], capture_output=True, text=True, timeout=60)


def _start(config_text, tmp_path):
    cfg = tmp_path / "robot2wd.conf"
    cfg.write_text(config_text, encoding="utf-8")
    env = {**os.environ, "ROBOT2WD_CONFIG": str(cfg), "ROBOT2WD_DRY_RUN": "1"}
    return subprocess.run(["bash", START], capture_output=True, text=True, timeout=30, env=env)


def test_install_writes_unit_and_default_config(tmp_path):
    r = _install(tmp_path)
    assert r.returncode == 0, r.stderr
    unit = (tmp_path / "etc/systemd/system/robot2wd.service").read_text(encoding="utf-8")
    assert f"User={getpass.getuser()}" in unit
    assert f"ExecStart={START}" in unit
    for line in ("Restart=on-failure", "KillSignal=SIGINT", "WantedBy=multi-user.target"):
        assert line in unit, line
    config = (tmp_path / "etc/default/robot2wd").read_text(encoding="utf-8")
    assert config == open(os.path.join(REPO, "scripts", "robot2wd.default"), encoding="utf-8").read()


def test_reinstall_keeps_the_users_config(tmp_path):
    (tmp_path / "etc/default").mkdir(parents=True)
    (tmp_path / "etc/default/robot2wd").write_text("MODE=nav\nMAP=/home/pi/maps/phong.yaml\n", encoding="utf-8")
    assert _install(tmp_path).returncode == 0
    assert (tmp_path / "etc/default/robot2wd").read_text(encoding="utf-8") == "MODE=nav\nMAP=/home/pi/maps/phong.yaml\n"


def test_uninstall_removes_the_unit_but_keeps_the_config(tmp_path):
    _install(tmp_path)
    assert _install(tmp_path, "--uninstall").returncode == 0
    assert not (tmp_path / "etc/systemd/system/robot2wd.service").exists()
    assert (tmp_path / "etc/default/robot2wd").exists()


@pytest.mark.skipif(not shutil.which("systemd-analyze"), reason="cần systemd-analyze")
def test_unit_file_is_valid_for_systemd(tmp_path):
    _install(tmp_path)
    r = subprocess.run(["systemd-analyze", "verify", "--man=no", str(tmp_path / "etc/systemd/system/robot2wd.service")],
                       capture_output=True, text=True, timeout=60)
    bad = [l for l in (r.stdout + r.stderr).splitlines() if "robot2wd.service" in l]
    assert not bad, bad


def test_default_config_starts_slam_with_stable_port_names(tmp_path):
    r = _start(open(os.path.join(REPO, "scripts", "robot2wd.default"), encoding="utf-8").read(), tmp_path)
    assert r.returncode == 0, r.stderr
    assert r.stdout.strip() == ("ros2 launch robot2wd_bringup real.launch.py mode:=slam serial_port:=/dev/robot2wd_pico "
                                "lidar_port:=/dev/robot2wd_lidar huskylens:=false")


def test_nav_mode_passes_the_map_and_huskylens(tmp_path):
    m = tmp_path / "phong.yaml"
    m.write_text("image: phong.pgm\n", encoding="utf-8")
    r = _start(f"MODE=nav\nMAP={m}\nHUSKYLENS=true\n", tmp_path)
    assert r.returncode == 0, r.stderr
    assert "mode:=nav" in r.stdout and f"map:={m}" in r.stdout and "huskylens:=true" in r.stdout


def test_nav_mode_without_an_existing_map_fails_clearly(tmp_path):
    for cfg in ("MODE=nav\n", "MODE=nav\nMAP=/khong/co/phong.yaml\n"):
        r = _start(cfg, tmp_path)
        assert r.returncode == 2 and "LỖI" in r.stderr and "MAP" in r.stderr, (cfg, r.stderr)


def test_unknown_mode_fails_clearly(tmp_path):
    r = _start("MODE=bay\n", tmp_path)
    assert r.returncode == 2 and "MODE" in r.stderr
