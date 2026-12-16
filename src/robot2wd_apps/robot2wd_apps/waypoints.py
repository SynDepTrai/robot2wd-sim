"""Đọc danh sách waypoint có tên từ file YAML."""
import math
from dataclasses import dataclass

import yaml


class WaypointError(ValueError):
    """File waypoint sai định dạng hoặc không đọc được."""


@dataclass(frozen=True)
class Waypoint:
    name: str
    x: float
    y: float
    yaw: float = 0.0
    tag: int | None = None  # ID tag HuskyLens ở trạm này (tuỳ chọn)


def _number(entry, key, default=None):
    if key not in entry:
        if default is not None:
            return default
        raise WaypointError(f"waypoint {entry.get('name', '?')!r} thiếu trường '{key}'")
    value = entry[key]
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise WaypointError(f"waypoint {entry.get('name', '?')!r}: '{key}' phải là số hữu hạn, nhận {value!r}")
    return float(value)


ALLOWED_KEYS = {"name", "x", "y", "yaw", "tag"}


def load_waypoints(path: str) -> list[Waypoint]:
    try:
        with open(path, encoding="utf-8") as f:
            data = yaml.safe_load(f)
    except FileNotFoundError:
        raise WaypointError(f"không tìm thấy file waypoint: {path}") from None
    except OSError as e:
        raise WaypointError(f"không đọc được file waypoint {path}: {e.strerror}") from None
    except yaml.YAMLError as e:
        raise WaypointError(f"file waypoint không phải YAML hợp lệ ({path}): {e}") from None
    entries = data.get("waypoints") if isinstance(data, dict) else None
    if entries is not None and not isinstance(entries, list):
        raise WaypointError(f"'waypoints' phải là danh sách, nhận {type(entries).__name__}: {path}")
    if not entries:
        raise WaypointError(f"danh sách waypoint trống: {path}")
    result, seen = [], set()
    for entry in entries:
        if not isinstance(entry, dict) or "name" not in entry:
            raise WaypointError(f"waypoint thiếu trường 'name': {entry!r}")
        unknown = set(entry) - ALLOWED_KEYS
        if unknown:
            raise WaypointError(f"waypoint {entry['name']!r} có khoá lạ {sorted(unknown)} (chỉ dùng name, x, y, yaw, tag)")
        name = str(entry["name"])
        if name in seen:
            raise WaypointError(f"tên waypoint trùng: {name!r}")
        seen.add(name)
        tag = entry.get("tag")
        if tag is not None and (isinstance(tag, bool) or not isinstance(tag, int) or tag < 1):
            raise WaypointError(f"waypoint {name!r}: 'tag' phải là số nguyên >= 1 (ID tag đã học), nhận {tag!r}")
        result.append(Waypoint(name, _number(entry, "x"), _number(entry, "y"), _number(entry, "yaw", 0.0), tag))
    return result
