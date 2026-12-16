import math

import pytest

from robot2wd_apps.report import markdown_table, read_csv_rows, summarize


def test_summarize_known_values():
    s = summarize([1.0, 2.0, 3.0, 4.0])
    assert s.n == 4 and s.mean == 2.5 and s.min == 1.0 and s.max == 4.0
    assert math.isclose(s.std, math.sqrt(5 / 3))  # độ lệch chuẩn mẫu (n - 1)


def test_summarize_single_value_has_zero_std():
    assert summarize([0.7]).std == 0.0


def test_summarize_empty_raises():
    with pytest.raises(ValueError, match="trống"):
        summarize([])


def test_summary_text_format():
    assert summarize([0.1, 0.3]).text(3) == "0.200 ± 0.141 (n=2)"


def test_markdown_table():
    t = markdown_table(["A", "B"], [["x", 1], ["y", 2]])
    assert t.splitlines() == ["| A | B |", "|---|---|", "| x | 1 |", "| y | 2 |"]


def test_read_csv_rows(tmp_path):
    p = tmp_path / "r.csv"
    p.write_text("a,b\n1,2\n3,4\n", encoding="utf-8")
    assert read_csv_rows(str(p)) == [{"a": "1", "b": "2"}, {"a": "3", "b": "4"}]


def test_report_end_to_end(tmp_path):
    from robot2wd_apps.report import main
    res, out = tmp_path / "results", tmp_path / "docs"
    (res / "ekf").mkdir(parents=True)
    (res / "umbmark.csv").write_text("direction,run,position_error_m,heading_error_rad\nccw,1,0.10,0.09\n"
                                     "ccw,2,0.12,0.10\ncw,1,0.15,-0.14\n", encoding="utf-8")
    (res / "nav.csv").write_text("goal,x,y,result,true_error_m,wall_seconds\n1,0,0,SUCCEEDED,0.08,10\n"
                                 "2,1,1,FAILED,0.9,150\n", encoding="utf-8")
    hdr = "t_s,yaw_err_with_imu_rad,pos_err_with_imu_m,yaw_err_no_imu_rad,pos_err_no_imu_m,yaw_err_imu_yaw_rad,pos_err_imu_yaw_m\n"
    for i, (a, b, c) in enumerate([(0.4, 0.7, 0.05), (0.5, 0.6, 0.03)]):
        (res / "ekf" / f"run{i}.csv").write_text(hdr + f"0,0,0,0,0,0,0\n90,{a},0.3,{b},0.6,{c},0.1\n", encoding="utf-8")
    assert main(["--results", str(res), "--out", str(out)]) == 0
    text = (out / "report.md").read_text(encoding="utf-8")
    assert "**1/2**" in text and "vyaw chỉ từ IMU" in text and "0.040 ± 0.014 (n=2)" in text
    assert (out / "ekf_yaw_error.png").stat().st_size > 1000


def test_report_without_results_fails_clearly(tmp_path):
    from robot2wd_apps.report import main
    assert main(["--results", str(tmp_path / "none"), "--out", str(tmp_path / "o")]) == 1
