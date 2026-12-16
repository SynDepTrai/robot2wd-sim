"""Tổng hợp kết quả đánh giá (results/*.csv) thành báo cáo Markdown + biểu đồ cho đồ án.

Dùng: ros2 run robot2wd_apps eval_report --results results --out docs/results
Đọc: results/umbmark.csv, results/nav.csv, results/ekf/*.csv (mỗi file một lần chạy eval_ekf_compare).
"""
import argparse
import csv
import glob
import os
import statistics
import sys
from dataclasses import dataclass


@dataclass(frozen=True)
class Summary:
    n: int
    mean: float
    std: float
    min: float
    max: float

    def text(self, digits=3) -> str:
        return f"{self.mean:.{digits}f} ± {self.std:.{digits}f} (n={self.n})"


def summarize(values) -> Summary:
    values = [float(v) for v in values]
    if not values:
        raise ValueError("danh sách giá trị trống")
    std = statistics.stdev(values) if len(values) > 1 else 0.0
    return Summary(len(values), statistics.fmean(values), std, min(values), max(values))


def markdown_table(headers, rows) -> str:
    lines = ["| " + " | ".join(str(h) for h in headers) + " |", "|" + "---|" * len(headers)]
    lines += ["| " + " | ".join(str(c) for c in row) + " |" for row in rows]
    return "\n".join(lines)


def read_csv_rows(path):
    with open(path, newline="", encoding="utf-8") as f:
        return list(csv.DictReader(f))


VARIANTS = {"no_imu": "Không IMU (vyaw từ encoder)", "with_imu": "Encoder + IMU cùng cho vyaw",
            "imu_yaw": "vyaw chỉ từ IMU"}


def _umbmark_section(path):
    rows = read_csv_rows(path)
    table = []
    for d, label in (("ccw", "Ngược chiều kim đồng hồ"), ("cw", "Cùng chiều kim đồng hồ")):
        sel = [r for r in rows if r["direction"] == d]
        if sel:
            table.append([label, summarize(r["position_error_m"] for r in sel).text(3),
                          summarize(r["heading_error_rad"] for r in sel).text(3)])
    return ("## UMBmark (hình vuông hở, cạnh 1,5 m, `odom_ang_bias` 0,01 rad/s)\n\n"
            + markdown_table(["Chiều", "Sai số điểm cuối (m)", "Sai số hướng (rad, có dấu)"], table))


def _nav_section(path):
    rows = read_csv_rows(path)
    ok = [r for r in rows if r["result"] == "SUCCEEDED"]
    lines = [f"## Nav2: {len(rows)} đích ngẫu nhiên trong phòng mô phỏng\n",
             f"- Tỉ lệ thành công: **{len(ok)}/{len(rows)}** ({100 * len(ok) / len(rows):.0f}%)"]
    if ok:
        lines.append(f"- Sai số vị trí thật tại đích (m): {summarize(r['true_error_m'] for r in ok).text(3)}, "
                     f"lớn nhất {max(float(r['true_error_m']) for r in ok):.3f}")
        lines.append(f"- Thời gian mỗi đích (s, đồng hồ thật): {summarize(r['wall_seconds'] for r in ok).text(1)}")
    return "\n".join(lines)


def _ekf_section(paths, out_dir):
    finals = {k: {"yaw": [], "pos": []} for k in VARIANTS}
    series = []
    for p in paths:
        rows = read_csv_rows(p)
        if not rows:
            continue
        series.append(rows)
        last = rows[-1]
        for k in VARIANTS:
            if f"yaw_err_{k}_rad" in last:
                finals[k]["yaw"].append(abs(float(last[f"yaw_err_{k}_rad"])))
                finals[k]["pos"].append(float(last[f"pos_err_{k}_m"]))
    table = [[VARIANTS[k], summarize(v["yaw"]).text(3), summarize(v["pos"]).text(3)]
             for k, v in finals.items() if v["yaw"]]
    text = ("## EKF: so sánh nguồn vận tốc góc (`odom_ang_bias` 0,02 rad/s, hình vuông 1,5 m)\n\n"
            "Sai số cuối lần chạy so với vị trí thật của Gazebo, sau khi căn góc ban đầu.\n\n"
            + markdown_table(["Cấu hình EKF", "Sai số hướng cuối (rad)", "Sai số vị trí cuối (m)"], table))
    plot = _plot_ekf(series, out_dir)
    if plot:
        text += f"\n\n![Sai số hướng theo thời gian]({os.path.basename(plot)})"
    return text


def _plot_ekf(series, out_dir):
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        return None
    fig, ax = plt.subplots(figsize=(7, 4))
    colors = {"no_imu": "#d62728", "with_imu": "#1f77b4", "imu_yaw": "#2ca02c"}
    for k, label in VARIANTS.items():
        for i, rows in enumerate(series):
            if f"yaw_err_{k}_rad" not in rows[0]:
                continue
            t = [float(r["t_s"]) for r in rows]
            y = [abs(float(r[f"yaw_err_{k}_rad"])) for r in rows]
            ax.plot(t, y, color=colors[k], alpha=0.35 if len(series) > 1 else 1.0, lw=1.2,
                    label=label if i == 0 else None)
    ax.set_xlabel("thời gian (s, đồng hồ mô phỏng)")
    ax.set_ylabel("|sai số hướng| (rad)")
    ax.set_title(f"Sai số hướng của 3 cấu hình EKF ({len(series)} lần chạy)")
    ax.grid(alpha=0.3)
    ax.legend()
    path = os.path.join(out_dir, "ekf_yaw_error.png")
    fig.tight_layout()
    fig.savefig(path, dpi=120)
    plt.close(fig)
    return path


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--results", default="results")
    ap.add_argument("--out", default="docs/results")
    args = ap.parse_args(argv)
    os.makedirs(args.out, exist_ok=True)
    sections = ["# Kết quả đánh giá trong mô phỏng\n\nSinh bởi `eval_report` từ các file CSV trong "
                f"`{args.results}/`. Mọi sai số đo bằng vị trí thật của Gazebo (`/ground_truth/pose`)."]
    found = False
    if os.path.isfile(os.path.join(args.results, "umbmark.csv")):
        sections.append(_umbmark_section(os.path.join(args.results, "umbmark.csv")))
        found = True
    if os.path.isfile(os.path.join(args.results, "nav.csv")):
        sections.append(_nav_section(os.path.join(args.results, "nav.csv")))
        found = True
    ekf = sorted(glob.glob(os.path.join(args.results, "ekf", "*.csv")))
    if ekf:
        sections.append(_ekf_section(ekf, args.out))
        found = True
    if not found:
        print(f"LỖI: không có file kết quả nào trong {args.results}/", file=sys.stderr)
        return 1
    path = os.path.join(args.out, "report.md")
    with open(path, "w", encoding="utf-8") as f:
        f.write("\n\n".join(sections) + "\n")
    print(f"Đã ghi {path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
