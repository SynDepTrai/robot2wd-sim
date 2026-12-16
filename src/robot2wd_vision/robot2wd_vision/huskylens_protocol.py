"""Giao thức HuskyLens (DFRobot, "HUSKYLENS Protocol.md" v0.5.1), không phụ thuộc ROS hay phần cứng.

Khung: 0x55 0xAA <địa chỉ 0x11> <độ dài dữ liệu> <lệnh> <dữ liệu...> <checksum = byte thấp của tổng mọi byte trước>.
Số 16 bit trong dữ liệu là little-endian.
"""
from dataclasses import dataclass, field

HEADER = b"\x55\xaa"
PROTOCOL_ADDRESS = 0x11
I2C_ADDRESS = 0x32

CMD_REQUEST = 0x20
CMD_REQUEST_BLOCKS = 0x21
CMD_REQUEST_ARROWS = 0x22
CMD_RETURN_INFO = 0x29
CMD_RETURN_BLOCK = 0x2A
CMD_RETURN_ARROW = 0x2B
CMD_REQUEST_KNOCK = 0x2C
CMD_REQUEST_ALGORITHM = 0x2D
CMD_RETURN_OK = 0x2E

ALGORITHMS = {
    "face_recognition": 0,
    "object_tracking": 1,
    "object_recognition": 2,
    "line_tracking": 3,
    "color_recognition": 4,
    "tag_recognition": 5,
    "object_classification": 6,
}


class ProtocolError(Exception):
    """Phản hồi của HuskyLens không đúng giao thức."""


@dataclass(frozen=True)
class Frame:
    command: int
    data: bytes


@dataclass(frozen=True)
class Block:
    """Khung chữ nhật trong ảnh 320 x 240: (x, y) là TÂM, id = thứ tự vật đã học (0 = thấy nhưng chưa học)."""
    x: int
    y: int
    w: int
    h: int
    id: int


@dataclass(frozen=True)
class Arrow:
    x_origin: int
    y_origin: int
    x_target: int
    y_target: int
    id: int


@dataclass
class Result:
    count: int
    learned: int
    frame: int
    blocks: list = field(default_factory=list)
    arrows: list = field(default_factory=list)


def _u16(data, i):
    return data[i] | (data[i + 1] << 8)


def build_frame(command: int, data: bytes = b"") -> bytes:
    body = HEADER + bytes([PROTOCOL_ADDRESS, len(data), command]) + bytes(data)
    return body + bytes([sum(body) & 0xFF])


def algorithm_frame(name: str) -> bytes:
    if name not in ALGORITHMS:
        raise ValueError(f"thuật toán không hợp lệ: {name!r}, chọn một trong {sorted(ALGORITHMS)}")
    return build_frame(CMD_REQUEST_ALGORITHM, ALGORITHMS[name].to_bytes(2, "little"))


class FrameParser:
    """Nhận từng đoạn byte (ví dụ mỗi lần đọc I2C 16 byte), trả về các khung hoàn chỉnh có checksum đúng."""

    def __init__(self):
        self._buf = bytearray()

    def feed(self, chunk: bytes) -> list:
        self._buf += chunk
        frames = []
        while True:
            start = self._buf.find(HEADER)
            if start < 0:
                del self._buf[:max(len(self._buf) - 1, 0)]  # giữ byte cuối: có thể là 0x55 của khung sau
                return frames
            del self._buf[:start]
            if len(self._buf) < 6:
                return frames
            length = self._buf[3]
            total = 6 + length
            if len(self._buf) < total:
                return frames
            raw = bytes(self._buf[:total])
            if self._buf[2] == PROTOCOL_ADDRESS and (sum(raw[:-1]) & 0xFF) == raw[-1]:
                frames.append(Frame(raw[4], raw[5:-1]))
                del self._buf[:total]
            else:
                del self._buf[:1]  # checksum sai: bỏ 0x55 này, tìm khung tiếp theo


def decode_result(frames) -> Result:
    """Một phản hồi cho lệnh REQUEST*: 1 khung INFO (số đối tượng), rồi đúng chừng ấy khung BLOCK/ARROW."""
    if not frames or frames[0].command != CMD_RETURN_INFO or len(frames[0].data) < 6:
        raise ProtocolError("phản hồi không bắt đầu bằng RETURN_INFO")
    info = frames[0].data
    result = Result(count=_u16(info, 0), learned=_u16(info, 2), frame=_u16(info, 4))
    objects = frames[1:1 + result.count]
    if len(objects) < result.count:
        raise ProtocolError(f"thiếu đối tượng: INFO báo {result.count}, nhận {len(objects)}")
    for f in objects:
        d = f.data
        if f.command == CMD_RETURN_BLOCK:
            result.blocks.append(Block(_u16(d, 0), _u16(d, 2), _u16(d, 4), _u16(d, 6), _u16(d, 8)))
        elif f.command == CMD_RETURN_ARROW:
            result.arrows.append(Arrow(_u16(d, 0), _u16(d, 2), _u16(d, 4), _u16(d, 6), _u16(d, 8)))
        else:
            raise ProtocolError(f"khung không mong đợi: lệnh 0x{f.command:02X}")
    return result
