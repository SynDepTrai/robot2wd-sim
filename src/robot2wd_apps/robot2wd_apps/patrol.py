"""Tuần tra qua các waypoint có tên bằng Nav2. Điểm thất bại hoặc quá hạn bị bỏ qua, patrol đi tiếp.

Chạy: ros2 run robot2wd_apps patrol --ros-args -p waypoints:=<file.yaml> -p loops:=1
Mỗi điểm in một dòng:  PATROL_RESULT name=<tên> loop=<n> ok=<True|False>
"""
import math
import sys
import time
from dataclasses import dataclass

from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import TaskResult

from robot2wd_apps.waypoints import Waypoint, WaypointError, load_waypoints


@dataclass(frozen=True)
class PatrolResult:
    name: str
    loop: int
    succeeded: bool


def _to_pose(wp: Waypoint) -> PoseStamped:
    pose = PoseStamped()
    pose.header.frame_id = "map"
    pose.pose.position.x, pose.pose.position.y = wp.x, wp.y
    pose.pose.orientation.z, pose.pose.orientation.w = math.sin(wp.yaw / 2), math.cos(wp.yaw / 2)
    return pose


def run_patrol(nav, waypoints, loops=1, poll_s=0.5, timeout_s=150.0, log=print) -> list[PatrolResult]:
    if not waypoints:
        raise ValueError("danh sách waypoint trống")
    if loops < 1:
        raise ValueError(f"loops phải >= 1, nhận {loops}")
    results = []
    for loop in range(1, loops + 1):
        for wp in waypoints:
            nav.goToPose(_to_pose(wp))
            deadline = time.monotonic() + timeout_s
            timed_out = False
            while not nav.isTaskComplete():
                if time.monotonic() > deadline:
                    nav.cancelTask()
                    timed_out = True
                    break
                time.sleep(poll_s)
            ok = (not timed_out) and nav.getResult() == TaskResult.SUCCEEDED
            results.append(PatrolResult(wp.name, loop, ok))
            log(f"PATROL_RESULT name={wp.name} loop={loop} ok={ok}")
    return results


def main(argv=None) -> int:
    import rclpy
    from nav2_simple_commander.robot_navigator import BasicNavigator

    rclpy.init(args=argv)
    nav = BasicNavigator()
    try:
        nav.declare_parameter("waypoints", "")
        nav.declare_parameter("loops", 1)
        nav.declare_parameter("goal_timeout", 150.0)
        path = nav.get_parameter("waypoints").value
        if not path:
            print("LỖI: thiếu tham số -p waypoints:=<file.yaml>", file=sys.stderr)
            return 2
        try:
            wps = load_waypoints(path)
        except WaypointError as e:
            print(f"LỖI: {e}", file=sys.stderr)
            return 2
        nav.waitUntilNav2Active()
        results = run_patrol(nav, wps, loops=nav.get_parameter("loops").value,
                             timeout_s=nav.get_parameter("goal_timeout").value)
        done = sum(r.succeeded for r in results)
        print(f"PATROL_SUMMARY ok={done} failed={len(results) - done}")
        return 0
    finally:
        nav.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
