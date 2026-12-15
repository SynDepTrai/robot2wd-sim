"""I7 (review): các script đánh giá phải kết thúc rõ ràng (mã 1 + thông báo) khi sim không chạy, không treo vô hạn."""
import subprocess

import pytest


@pytest.mark.parametrize("script", ["eval_umbmark", "eval_ekf_compare", "eval_nav"])
def test_eval_script_fails_fast_without_simulator(script, tmp_path):
    r = subprocess.run(["ros2", "run", "robot2wd_apps", script, "--ready-timeout", "3", "--out", str(tmp_path / "o.csv")],
                       capture_output=True, text=True, timeout=45)
    assert r.returncode == 1, (r.returncode, r.stderr[-300:])
    assert "LỖI" in r.stderr
