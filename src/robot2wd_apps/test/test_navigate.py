"""goto(): kết quả của MỘT đích. Navigator giả mô phỏng đúng các bẫy của BasicNavigator thật:
goToPose() trả False khi đích bị từ chối nhưng result/status của đích TRƯỚC vẫn còn (SUCCEEDED giả)."""
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import TaskResult

from robot2wd_apps.navigate import goto


class StaleNavigator:
    def __init__(self, accept=True, hang=False, result=TaskResult.SUCCEEDED):
        self.accept, self.hang, self.result = accept, hang, result
        self.cancelled = 0

    def goToPose(self, pose):
        return self.accept

    def isTaskComplete(self):
        return not self.hang if self.accept else True   # từ chối: future cũ đã xong, báo "xong" ngay

    def getResult(self):
        return self.result                              # luôn là kết quả cũ SUCCEEDED

    def cancelTask(self):
        self.cancelled += 1


def test_accepted_goal_that_succeeds():
    assert goto(StaleNavigator(), PoseStamped(), timeout_s=1, poll_s=0.0) is True


def test_accepted_goal_that_fails():
    assert goto(StaleNavigator(result=TaskResult.FAILED), PoseStamped(), timeout_s=1, poll_s=0.0) is False


def test_rejected_goal_is_a_failure_even_though_stale_result_says_succeeded():
    assert goto(StaleNavigator(accept=False), PoseStamped(), timeout_s=1, poll_s=0.0) is False


def test_timeout_is_a_failure_and_cancels_even_though_stale_result_says_succeeded():
    nav = StaleNavigator(hang=True)
    assert goto(nav, PoseStamped(), timeout_s=0.05, poll_s=0.01) is False
    assert nav.cancelled == 1


def test_on_poll_is_called_while_waiting():
    calls = []
    nav = StaleNavigator(hang=True)
    goto(nav, PoseStamped(), timeout_s=0.05, poll_s=0.01, on_poll=lambda: calls.append(1))
    assert len(calls) >= 2
