"""UMBmark: chạy hình vuông hở theo cả hai chiều, đo sai số điểm cuối bằng vị trí thật của Gazebo.

Cần: sim đang chạy (ros2 launch robot2wd_bringup sim.launch.py) và EKF
(ros2 launch robot2wd_bringup ekf.launch.py). Ghi CSV vào results/umbmark.csv.
"""
import argparse
import sys

import rclpy

from robot2wd_apps.eval_common import EvalNode, drive_square, place_robot, write_csv
from robot2wd_apps.metrics import angle_error, umbmark_error


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--side", type=float, default=1.5, help="cạnh hình vuông (m)")
    ap.add_argument("--runs", type=int, default=1, help="số lần mỗi chiều")
    ap.add_argument("--start", default="-0.5,0.2", help="điểm xuất phát x,y (tránh hộp trong room.sdf)")
    ap.add_argument("--ready-timeout", type=float, default=60.0, help="giây thật chờ sim/EKF sẵn sàng")
    ap.add_argument("--out", default="results/umbmark.csv")
    args = ap.parse_args(argv)
    sx, sy = (float(v) for v in args.start.split(","))

    rclpy.init()
    node = EvalNode("eval_umbmark")
    rows = []
    try:
        if not node.wait_ready(timeout=args.ready_timeout):
            print("LỖI: không có /ground_truth/pose hoặc /odom (sim + EKF đã chạy chưa?)", file=sys.stderr)
            return 1
        for direction, ccw in (("ccw", True), ("cw", False)):
            for run in range(1, args.runs + 1):
                place_robot(sx, sy, 0.0)
                node.wait_sim_seconds(1.0)
                start = node.truth
                drive_square(node, args.side, ccw)
                end = node.truth
                err = umbmark_error(start[:2], end[:2])
                herr = angle_error(end[2], start[2])
                rows.append([direction, run, f"{err:.4f}", f"{herr:.4f}"])
                print(f"UMBMARK dir={direction} run={run} pos_err={err:.3f} m heading_err={herr:.3f} rad")
        write_csv(args.out, ["direction", "run", "position_error_m", "heading_error_rad"], rows)
        print(f"Đã ghi {args.out}")
        return 0
    except TimeoutError as e:
        print(f"LỖI: {e}", file=sys.stderr)
        return 1
    finally:
        node.cmd(0.0, 0.0)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
