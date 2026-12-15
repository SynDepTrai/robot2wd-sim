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
