"""Các số đo đánh giá (hướng C): sai số odometry, tỉ lệ thành công, sai số vị trí và góc."""
import math

import numpy as np


def umbmark_error(start, end) -> float:
    """Khoảng cách (m) giữa điểm cuối và điểm đầu sau khi chạy hình vuông khép kín."""
    return math.hypot(end[0] - start[0], end[1] - start[1])


def success_rate(results) -> float:
    results = list(results)
    if not results:
        raise ValueError("danh sách kết quả trống")
    return sum(bool(r) for r in results) / len(results)


def position_error(estimated: np.ndarray, truth: np.ndarray) -> dict:
    """Sai số vị trí (m) giữa hai chuỗi điểm (N, 2): trung bình, RMS, lớn nhất."""
    estimated, truth = np.asarray(estimated, dtype=float), np.asarray(truth, dtype=float)
    if estimated.shape != truth.shape:
        raise ValueError(f"kích thước không khớp: {estimated.shape} và {truth.shape}")
    if estimated.size == 0:
        raise ValueError("chuỗi điểm trống")
    d = np.linalg.norm(estimated - truth, axis=1)
    return {"mean": float(d.mean()), "rms": float(math.sqrt(np.mean(d ** 2))), "max": float(d.max())}


def angle_error(estimated: float, truth: float) -> float:
    """Sai số góc có dấu (rad), quy về (-pi, pi]."""
    return math.atan2(math.sin(estimated - truth), math.cos(estimated - truth))
