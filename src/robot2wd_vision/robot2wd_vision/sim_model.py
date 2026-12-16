"""Mô hình HuskyLens cho mô phỏng: biết vị trí thật của robot và vị trí các tag trong phòng, tính khung tag trên ảnh
320 x 240 giống kết quả HuskyLens trả về (thuật toán nhận diện tag). Mô hình camera lỗ kim, không mô phỏng che khuất.
"""
import math
from dataclasses import dataclass

import yaml

from robot2wd_vision.huskylens_protocol import Block

WIDTH, HEIGHT = 320, 240


@dataclass(frozen=True)
class Tag:
    id: int
    x: float
    y: float
    yaw: float   # hướng pháp tuyến mặt tag (hướng mà mặt có hình in quay ra), rad
    size: float  # cạnh tag, m


@dataclass(frozen=True)
class Camera:
    x_offset: float       # m, camera đặt trước tâm trục bánh
    hfov: float           # rad, góc nhìn ngang
    max_range: float      # m, xa hơn thì HuskyLens không đọc được tag
    max_obliquity: float  # rad, nhìn tag xiên hơn góc này thì không đọc được


def _wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def visible_blocks(rx, ry, ryaw, tags, cam: Camera) -> list:
    f = (WIDTH / 2) / math.tan(cam.hfov / 2)
    cx, cy = rx + cam.x_offset * math.cos(ryaw), ry + cam.x_offset * math.sin(ryaw)
    out = []
    for t in tags:
        dx, dy = t.x - cx, t.y - cy
        dist = math.hypot(dx, dy)
        bearing = _wrap(math.atan2(dy, dx) - ryaw)
        obliquity = _wrap(math.atan2(-dy, -dx) - t.yaw)
        if dist < 0.05 or dist > cam.max_range or abs(bearing) > cam.hfov / 2 or abs(obliquity) > cam.max_obliquity:
            continue
        depth = dist * math.cos(bearing)
        x = WIDTH / 2 - f * math.tan(bearing)
        w = f * t.size * math.cos(obliquity) / depth
        h = f * t.size / depth
        out.append(Block(int(round(x)), HEIGHT // 2, int(round(w)), int(round(h)), int(t.id)))
    return out


def load_tags(path) -> list:
    with open(path, encoding="utf-8") as f:
        data = yaml.safe_load(f) or {}
    return [Tag(int(t["id"]), float(t["x"]), float(t["y"]), float(t["yaw"]), float(t["size"])) for t in data.get("tags", [])]
