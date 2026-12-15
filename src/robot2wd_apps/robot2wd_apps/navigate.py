"""Gửi một đích cho Nav2 và trả về thành công/thất bại, dùng chung cho patrol và eval_nav."""
import time

from nav2_simple_commander.robot_navigator import TaskResult


def goto(nav, pose, timeout_s: float, poll_s: float = 0.5, on_poll=None) -> bool:
    """True chỉ khi Nav2 báo SUCCEEDED cho CHÍNH đích này.

    BasicNavigator.goToPose() trả False khi đích bị từ chối (ví dụ không lấy được pose robot) nhưng giữ nguyên
    result/status của đích trước, nên getResult() sẽ báo SUCCEEDED giả. Quá hạn cũng vậy: sau cancelTask() trạng thái
    chưa cập nhật. Hai trường hợp đó phải là thất bại.
    """
    if nav.goToPose(pose) is False:
        return False
    deadline = time.monotonic() + timeout_s
    while not nav.isTaskComplete():
        if time.monotonic() > deadline:
            nav.cancelTask()
            return False
        if on_poll:
            on_poll()
        time.sleep(poll_s)
    return nav.getResult() == TaskResult.SUCCEEDED
