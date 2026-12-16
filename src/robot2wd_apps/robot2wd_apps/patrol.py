"""Tuần tra qua các waypoint có tên bằng Nav2. Điểm thất bại hoặc quá hạn bị bỏ qua, patrol đi tiếp.

Chạy: ros2 run robot2wd_apps patrol --ros-args -p waypoints:=<file.yaml> -p loops:=1
Mỗi điểm in một dòng:  PATROL_RESULT name=<tên> loop=<n> ok=<True|False>
"""
import math
import sys
from dataclasses import dataclass

from geometry_msgs.msg import PoseStamped
from robot2wd_apps.navigate import goto
from robot2wd_apps.waypoints import Waypoint, WaypointError, load_waypoints


@dataclass(frozen=True)
class PatrolResult:
    name: str
    loop: int
    succeeded: bool
    tag: str | None = None  # kết quả xác nhận trạm: confirmed / wrong:<id> / missing / skipped; None nếu trạm không có tag


def _to_pose(wp: Waypoint) -> PoseStamped:
    pose = PoseStamped()
    pose.header.frame_id = "map"
    pose.pose.position.x, pose.pose.position.y = wp.x, wp.y
    pose.pose.orientation.z, pose.pose.orientation.w = math.sin(wp.yaw / 2), math.cos(wp.yaw / 2)
    return pose


def run_patrol(nav, waypoints, loops=1, poll_s=0.5, timeout_s=150.0, log=print, verify=None) -> list[PatrolResult]:
    """verify(wp) -> 'confirmed' / 'wrong:...' / 'missing': gọi sau khi tới trạm có tag; chỉ 'confirmed' mới tính thành công."""
    if not waypoints:
        raise ValueError("danh sách waypoint trống")
    if loops < 1:
        raise ValueError(f"loops phải >= 1, nhận {loops}")
    results = []
    for loop in range(1, loops + 1):
        for wp in waypoints:
            ok = goto(nav, _to_pose(wp), timeout_s, poll_s)
            tag = None
            if wp.tag is not None and verify is not None:
                tag = verify(wp) if ok else "skipped"
                ok = ok and tag == "confirmed"
            results.append(PatrolResult(wp.name, loop, ok, tag))
            log(f"PATROL_RESULT name={wp.name} loop={loop} ok={ok}" + (f" tag={tag}" if tag is not None else ""))
    return results


def patrol_exit_code(results) -> int:
    """0: có ít nhất một điểm thành công; 3: mọi điểm đều thất bại (1: Nav2 không lên, 2: cấu hình sai)."""
    return 0 if any(r.succeeded for r in results) else 3


def _positive_int(name, value) -> int:
    if isinstance(value, bool) or not isinstance(value, (int, float)) or value != int(value) or value < 1:
        raise ValueError(f"{name} phải là số nguyên >= 1, nhận {value!r}")
    return int(value)


def _positive_float(name, value) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not value > 0:
        raise ValueError(f"{name} phải là số > 0, nhận {value!r}")
    return float(value)


def main(argv=None) -> int:
    import rclpy
    from nav2_simple_commander.robot_navigator import BasicNavigator

    from rcl_interfaces.msg import ParameterDescriptor

    from robot2wd_apps.eval_common import time_limit

    rclpy.init(args=argv)
    nav = BasicNavigator()
    try:
        # dynamic_typing: cho phép -p goal_timeout:=150 (số nguyên) và -p loops:=2.0 mà không sập
        free = ParameterDescriptor(dynamic_typing=True)
        nav.declare_parameter("waypoints", "")
        nav.declare_parameter("loops", 1, free)
        nav.declare_parameter("goal_timeout", 150.0, free)
        nav.declare_parameter("nav2_timeout", 300.0, free)
        nav.declare_parameter("verify_tags", True)          # trạm có 'tag' thì xác nhận bằng HuskyLens
        nav.declare_parameter("tag_timeout", 5.0, free)     # giây chờ thấy tag ở mỗi trạm
        nav.declare_parameter("align_to_tag", True)         # đúng tag thì xoay cho tag vào giữa ảnh
        path = nav.get_parameter("waypoints").value
        if not path:
            print("LỖI: thiếu tham số -p waypoints:=<file.yaml>", file=sys.stderr)
            return 2
        try:
            wps = load_waypoints(path)
            loops = _positive_int("loops", nav.get_parameter("loops").value)
            goal_timeout = _positive_float("goal_timeout", nav.get_parameter("goal_timeout").value)
            nav2_timeout = _positive_float("nav2_timeout", nav.get_parameter("nav2_timeout").value)
        except (WaypointError, ValueError) as e:
            print(f"LỖI: {e}", file=sys.stderr)
            return 2
        try:
            with time_limit(nav2_timeout, f"Nav2 chưa active sau {nav2_timeout:.0f}s (nav.launch.py đã chạy chưa?)"):
                nav.waitUntilNav2Active()
        except TimeoutError as e:
            print(f"LỖI: {e}", file=sys.stderr)
            return 1
        verify = None
        if nav.get_parameter("verify_tags").value and any(wp.tag is not None for wp in wps):
            from robot2wd_apps.tag_verifier import TagVerifier
            verify = TagVerifier(nav, timeout=float(nav.get_parameter("tag_timeout").value),
                                 align=nav.get_parameter("align_to_tag").value)
        results = run_patrol(nav, wps, loops=loops, timeout_s=goal_timeout, verify=verify)
        done = sum(r.succeeded for r in results)
        print(f"PATROL_SUMMARY ok={done} failed={len(results) - done}")
        return patrol_exit_code(results)
    finally:
        nav.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
