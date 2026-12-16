"""package.xml của robot2wd phải giải được bằng rosdep (scripts/setup_robot.sh và micro_ros_setup đều chạy rosdep)."""
import glob
import os
import shutil
import subprocess
import xml.etree.ElementTree as ET

import pytest

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
MANIFESTS = sorted(glob.glob(os.path.join(REPO, "src", "robot2wd_*", "package.xml")))


def test_all_manifests_found():
    names = sorted(os.path.basename(os.path.dirname(p)) for p in MANIFESTS)
    assert names == ["robot2wd_apps", "robot2wd_bringup", "robot2wd_description", "robot2wd_vision"]


@pytest.mark.parametrize("path", MANIFESTS, ids=lambda p: os.path.basename(os.path.dirname(p)))
def test_no_invalid_ament_python_dependency(path):
    """ament_python là build_type, không phải khoá rosdep: khai báo nó làm rosdep dừng với 'Cannot locate rosdep definition'."""
    root = ET.parse(path).getroot()
    deps = [e.text for e in root if e.tag.endswith("depend")]
    assert "ament_python" not in deps
    assert root.find("export/build_type").text == "ament_python"


@pytest.mark.skipif(not shutil.which("rosdep") or not os.path.isdir(os.path.expanduser("~/.ros/rosdep/sources.cache")),
                    reason="cần rosdep đã chạy 'rosdep update'")
def test_rosdep_resolves_every_key():
    pkgs = " ".join(os.path.dirname(p) for p in MANIFESTS)
    r = subprocess.run(f"rosdep install --simulate --from-paths {pkgs} --ignore-src -y",
                       shell=True, capture_output=True, text=True, timeout=120)
    assert "Cannot locate rosdep definition" not in r.stdout + r.stderr, r.stderr[-500:]
