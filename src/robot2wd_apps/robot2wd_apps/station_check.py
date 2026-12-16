"""Xác nhận đã đến đúng trạm bằng tag HuskyLens, và căn giữa tag trong ảnh. Logic thuần, không phụ thuộc ROS."""
from collections import Counter

IMAGE_CENTER_X = 160  # ảnh HuskyLens rộng 320 px


class StationCheck:
    """Mỗi khung ảnh gọi update(danh sách ID thấy được). Đúng tag xuất hiện min_hits khung liên tiếp thì 'confirmed'.
    Hết giờ gọi finish(): thấy tag khác đủ min_hits khung thì 'wrong:<id,...>', không thấy gì thì 'missing'.
    ID 0 (HuskyLens thấy nhưng chưa học) bị bỏ qua."""

    def __init__(self, expected_id: int, min_hits: int = 3):
        self.expected, self.min_hits = expected_id, min_hits
        self._streak = 0
        self._others = Counter()

    def update(self, ids):
        ids = {i for i in ids if i > 0}
        self._streak = self._streak + 1 if self.expected in ids else 0
        for i in ids - {self.expected}:
            self._others[i] += 1
        return "confirmed" if self._streak >= self.min_hits else None

    def finish(self) -> str:
        if self._streak >= self.min_hits:
            return "confirmed"
        wrong = sorted(i for i, n in self._others.items() if n >= self.min_hits)
        return "wrong:" + ",".join(map(str, wrong)) if wrong else "missing"


def align_command(tag_x, gain=1.5, max_w=0.4, tol_px=8):
    """Vận tốc góc (rad/s) để đưa tâm tag về giữa ảnh; tag lệch trái (x < 160) thì quay trái (w > 0)."""
    err = (IMAGE_CENTER_X - tag_x) / IMAGE_CENTER_X
    if abs(tag_x - IMAGE_CENTER_X) <= tol_px:
        return 0.0, True
    return max(-max_w, min(max_w, gain * err)), False
