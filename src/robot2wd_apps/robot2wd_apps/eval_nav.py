"""Nav2: gửi N đích ngẫu nhiên trong vùng trống, đo tỉ lệ thành công và sai số vị trí thật tại đích.

Cần: sim + nav (ros2 launch robot2wd_bringup nav.launch.py map:=<room.yaml>). Ghi results/nav.csv.
"""
import argparse
import math
import random
import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from rclpy.parameter import Parameter

from robot2wd_apps.eval_common import EvalNode, write_csv
from robot2wd_apps.metrics import position_error, success_rate

BOXES = [(1.5, 1.0), (-1.2, -1.0), (0.8, -1.8)]  # tâm hộp 0,4 x 0,4 m trong room.sdf


def sample_goals(n, seed, avoid_xy=(0.0, 0.0), margin=0.55, half_room=2.5, min_dist=0.8):
    """N đích ngẫu nhiên cách hộp >= margin và cách điểm avoid_xy >= min_dist (có seed để lặp lại)."""
    rng, goals = random.Random(seed), []
    while len(goals) < n:
        x, y = rng.uniform(-half_room, half_room), rng.uniform(-half_room, half_room)
        if all(max(abs(x - bx), abs(y - by)) > 0.2 + margin for bx, by in BOXES) \
                and math.hypot(x - avoid_xy[0], y - avoid_xy[1]) >= min_dist:
            goals.append((x, y))
            avoid_xy = (x, y)
    return goals


def _pose(x, y, yaw=0.0):
    p = PoseStamped()
    p.header.frame_id = "map"
    p.pose.position.x, p.pose.position.y = x, y
    p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return p


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--n", type=int, default=5)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--timeout", type=float, default=150.0, help="giây mỗi đích")
    ap.add_argument("--out", default="results/nav.csv")
    args = ap.parse_args(argv)
    if args.n < 1:
        print("LỖI: --n phải >= 1", file=sys.stderr)
        return 2

    rclpy.init()
    tracker = EvalNode("eval_nav_truth", odom_topics=())
    nav = BasicNavigator("eval_nav")
    nav.set_parameters([Parameter("use_sim_time", Parameter.Type.BOOL, True)])
    rows, results, est, truth = [], [], [], []
    try:
        for _ in range(100):
            tracker.spin(0.1)
            if tracker.truth:
                break
        if tracker.truth is None:
            print("LỖI: không có /ground_truth/pose", file=sys.stderr)
            return 1
        tx, ty, tyaw = tracker.truth
        nav.setInitialPose(_pose(tx, ty, tyaw))
        nav.waitUntilNav2Active()
        for i, (gx, gy) in enumerate(sample_goals(args.n, args.seed, (tx, ty)), 1):
            t0 = time.monotonic()
            nav.goToPose(_pose(gx, gy))
            while not nav.isTaskComplete():
                tracker.spin(0.1)
                if time.monotonic() - t0 > args.timeout:
                    nav.cancelTask()
                    break
                time.sleep(0.2)
            ok = nav.getResult() == TaskResult.SUCCEEDED
            tracker.wait_sim_seconds(0.5)
            fx, fy, _ = tracker.truth
            err = math.hypot(fx - gx, fy - gy)
            results.append(ok)
            if ok:
                est.append([gx, gy])
                truth.append([fx, fy])
            rows.append([i, f"{gx:.2f}", f"{gy:.2f}", "SUCCEEDED" if ok else "FAILED", f"{err:.3f}",
                         f"{time.monotonic() - t0:.1f}"])
            print(f"NAV goal={i} ({gx:.2f},{gy:.2f}) ok={ok} true_err={err:.3f} m")
        write_csv(args.out, ["goal", "x", "y", "result", "true_error_m", "wall_seconds"], rows)
        print(f"NAV_SUMMARY success_rate={success_rate(results):.2f}")
        if est:
            e = position_error(np.array(truth), np.array(est))
            print(f"NAV_SUMMARY position_error mean={e['mean']:.3f} rms={e['rms']:.3f} max={e['max']:.3f} m")
        return 0
    finally:
        nav.destroy_node()
        tracker.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
