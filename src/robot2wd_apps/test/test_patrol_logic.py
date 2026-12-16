"""Logic tuần tra với navigator giả (không cần sim)."""
import pytest
from nav2_simple_commander.robot_navigator import TaskResult

from robot2wd_apps.patrol import PatrolResult, run_patrol
from robot2wd_apps.waypoints import Waypoint


class FakeNavigator:
    def __init__(self, fail_names=(), hang_names=()):
        self.fail_names, self.hang_names = set(fail_names), set(hang_names)
        self.visited, self.cancelled, self._current = [], 0, None

    def goToPose(self, pose):
        self._current = (round(pose.pose.position.x, 3), round(pose.pose.position.y, 3))
        self.visited.append(self._current)

    def isTaskComplete(self):
        return self._current not in self.hang_names

    def getResult(self):
        return TaskResult.FAILED if self._current in self.fail_names else TaskResult.SUCCEEDED

    def cancelTask(self):
        self.cancelled += 1
        self._current = None


WPS = [Waypoint("a", 1.0, 0.0, 0.0), Waypoint("b", 2.0, 0.0, 0.0), Waypoint("c", 3.0, 0.0, 0.0)]


def test_visits_all_points_in_order():
    nav = FakeNavigator()
    res = run_patrol(nav, WPS, loops=1, poll_s=0.0)
    assert nav.visited == [(1.0, 0.0), (2.0, 0.0), (3.0, 0.0)]
    assert res == [PatrolResult("a", 1, True), PatrolResult("b", 1, True), PatrolResult("c", 1, True)]


def test_failed_point_is_skipped_and_patrol_continues():
    nav = FakeNavigator(fail_names=[(2.0, 0.0)])
    res = run_patrol(nav, WPS, loops=1, poll_s=0.0)
    assert [(r.name, r.succeeded) for r in res] == [("a", True), ("b", False), ("c", True)]


def test_loops_repeat_the_route():
    res = run_patrol(FakeNavigator(), WPS, loops=2, poll_s=0.0)
    assert [(r.loop, r.name) for r in res] == [(1, "a"), (1, "b"), (1, "c"), (2, "a"), (2, "b"), (2, "c")]


def test_hanging_goal_times_out_cancels_and_continues():
    nav = FakeNavigator(hang_names=[(2.0, 0.0)])
    res = run_patrol(nav, WPS, loops=1, poll_s=0.01, timeout_s=0.05)
    assert [(r.name, r.succeeded) for r in res] == [("a", True), ("b", False), ("c", True)]
    assert nav.cancelled == 1


def test_empty_waypoint_list_raises():
    with pytest.raises(ValueError, match="trống"):
        run_patrol(FakeNavigator(), [], loops=1, poll_s=0.0)


def test_non_positive_loops_raises():
    with pytest.raises(ValueError, match="loops"):
        run_patrol(FakeNavigator(), WPS, loops=0, poll_s=0.0)


def test_cli_reports_bad_waypoint_file_with_exit_code_2(tmp_path):
    """Không cần Nav2: file waypoint hỏng phải báo lỗi rõ và thoát mã 2."""
    import subprocess
    bad = tmp_path / "bad.yaml"
    bad.write_text("waypoints: []\n", encoding="utf-8")
    r = subprocess.run(["ros2", "run", "robot2wd_apps", "patrol", "--ros-args", "-p", f"waypoints:={bad}"],
                       capture_output=True, text=True, timeout=60)
    assert r.returncode == 2
    assert "trống" in r.stderr


def test_rejected_goal_is_reported_as_failure_not_stale_success():
    class RejectingNav(FakeNavigator):
        def goToPose(self, pose):
            super().goToPose(pose)
            return pose.pose.position.x != 2.0   # đích b bị bt_navigator từ chối

    res = run_patrol(RejectingNav(), WPS, loops=1, poll_s=0.0)
    assert [(r.name, r.succeeded) for r in res] == [("a", True), ("b", False), ("c", True)]


def _cli(tmp_path, content, *params):
    import subprocess
    wp = tmp_path / "wp.yaml"
    wp.write_text(content, encoding="utf-8")
    args = ["ros2", "run", "robot2wd_apps", "patrol", "--ros-args", "-p", f"waypoints:={wp}"]
    for p in params:
        args += ["-p", p]
    return subprocess.run(args, capture_output=True, text=True, timeout=30)


def test_cli_accepts_integer_goal_timeout_as_documented_in_readme(tmp_path):
    """I2 (review): -p goal_timeout:=150 (số nguyên) không được làm sập patrol bằng InvalidParameterTypeException."""
    r = _cli(tmp_path, "waypoints: []\n", "goal_timeout:=150")
    assert r.returncode == 2 and "trống" in r.stderr, r.stderr[-400:]


def test_cli_rejects_non_positive_loops_before_waiting_for_nav2(tmp_path):
    r = _cli(tmp_path, "waypoints:\n  - {name: a, x: 1, y: 1}\n", "loops:=0")
    assert r.returncode == 2 and "loops" in r.stderr, r.stderr[-400:]


def test_cli_rejects_non_positive_goal_timeout(tmp_path):
    r = _cli(tmp_path, "waypoints:\n  - {name: a, x: 1, y: 1}\n", "goal_timeout:=0")
    assert r.returncode == 2 and "goal_timeout" in r.stderr, r.stderr[-400:]


def test_cli_gives_up_clearly_when_nav2_is_not_running(tmp_path):
    """Trước đây patrol chờ waitUntilNav2Active() vô hạn khi Nav2 chưa chạy."""
    r = _cli(tmp_path, "waypoints:\n  - {name: a, x: 1, y: 1}\n", "nav2_timeout:=3")
    assert r.returncode == 1 and "Nav2" in r.stderr, (r.returncode, r.stderr[-300:])


def test_station_tag_is_verified_after_arrival_and_decides_success():
    wps = [Waypoint("a", 1.0, 0.0, 0.0, tag=1), Waypoint("b", 2.0, 0.0, 0.0, tag=2), Waypoint("c", 3.0, 0.0, 0.0)]
    verdicts = {"a": "confirmed", "b": "wrong:5"}
    lines = []
    res = run_patrol(FakeNavigator(), wps, loops=1, poll_s=0.0, verify=lambda wp: verdicts[wp.name], log=lines.append)
    assert [(r.name, r.succeeded, r.tag) for r in res] == [("a", True, "confirmed"), ("b", False, "wrong:5"), ("c", True, None)]
    assert "tag=wrong:5" in lines[1] and "tag=" not in lines[2]


def test_tag_is_not_checked_when_navigation_failed():
    calls = []
    wps = [Waypoint("b", 2.0, 0.0, 0.0, tag=2)]
    res = run_patrol(FakeNavigator(fail_names=[(2.0, 0.0)]), wps, loops=1, poll_s=0.0,
                     verify=lambda wp: calls.append(wp) or "confirmed")
    assert calls == [] and res[0].tag == "skipped" and not res[0].succeeded


def test_exit_code_reports_a_patrol_where_every_point_failed():
    from robot2wd_apps.patrol import patrol_exit_code
    assert patrol_exit_code([PatrolResult("a", 1, True), PatrolResult("b", 1, False)]) == 0
    assert patrol_exit_code([PatrolResult("a", 1, False), PatrolResult("b", 1, False, "missing")]) == 3
