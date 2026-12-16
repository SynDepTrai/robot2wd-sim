"""So sánh EKF có IMU và không IMU trên cùng một lần chạy hình vuông.

Ba cấu hình: encoder + IMU cùng cho vyaw, không IMU, vyaw chỉ từ IMU.
Cần: sim với độ lệch góc odometry (ros2 launch robot2wd_bringup sim.launch.py odom_ang_bias:=0.02)
và ros2 launch robot2wd_bringup ekf_compare.launch.py. Ghi results/ekf_compare.csv (mẫu theo thời gian).
"""
import argparse
import math
import sys

import rclpy

from robot2wd_apps.eval_common import EvalNode, drive_square, place_robot, write_csv
from robot2wd_apps.metrics import angle_error

TOPICS = {"with_imu": "/odom/with_imu", "no_imu": "/odom/no_imu", "imu_yaw": "/odom/imu_yaw"}


def relative_errors(truth0, truth, est0, est):
    """Sai số yaw (rad, có dấu) và sai số dịch chuyển (m) của ước lượng so với thực, sau khi căn góc đầu."""
    dyaw = angle_error(angle_error(est[2], est0[2]), angle_error(truth[2], truth0[2]))
    rot = truth0[2] - est0[2]
    ex, ey = est[0] - est0[0], est[1] - est0[1]
    px, py = ex * math.cos(rot) - ey * math.sin(rot), ex * math.sin(rot) + ey * math.cos(rot)
    return dyaw, math.hypot(px - (truth[0] - truth0[0]), py - (truth[1] - truth0[1]))


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--side", type=float, default=1.5)
    ap.add_argument("--start", default="-0.5,0.2")
    ap.add_argument("--ready-timeout", type=float, default=60.0, help="giây thật chờ sim/EKF sẵn sàng")
    ap.add_argument("--out", default="results/ekf_compare.csv")
    args = ap.parse_args(argv)
    sx, sy = (float(v) for v in args.start.split(","))

    rclpy.init()
    node = EvalNode("eval_ekf_compare", odom_topics=tuple(TOPICS.values()))
    rows = []
    try:
        if not all(node.wait_ready(t, timeout=args.ready_timeout) for t in TOPICS.values()):
            print("LỖI: thiếu /ground_truth/pose hoặc /odom/with_imu, /odom/no_imu", file=sys.stderr)
            return 1
        place_robot(sx, sy, 0.0)
        node.wait_sim_seconds(1.0)
        truth0 = node.truth
        est0 = {k: node.odom[t] for k, t in TOPICS.items()}
        t_start = node.get_clock().now()

        def sample():
            t = (node.get_clock().now() - t_start).nanoseconds * 1e-9
            if rows and t - rows[-1][0] < 1.0:
                return
            row = [round(t, 1)]
            for k, topic in TOPICS.items():
                dyaw, dpos = relative_errors(truth0, node.truth, est0[k], node.odom[topic])
                row += [f"{dyaw:.4f}", f"{dpos:.4f}"]
            rows.append(row)

        # odometry điều khiển bằng EKF không IMU là nguồn kém nhất, nên dùng nó để lái: bước 'không lợi thế'
        drive_square(node, args.side, True, odom_topic=TOPICS["no_imu"], on_tick=sample)
        node.wait_sim_seconds(1.0)
        sample()
        header = ["t_s"] + [c for k in TOPICS for c in (f"yaw_err_{k}_rad", f"pos_err_{k}_m")]
        write_csv(args.out, header, rows)
        last = rows[-1]
        for i, k in enumerate(TOPICS):
            print(f"EKF_COMPARE final {k}: yaw_err={abs(float(last[1 + 2 * i])):.4f} rad pos_err={float(last[2 + 2 * i]):.3f} m")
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
