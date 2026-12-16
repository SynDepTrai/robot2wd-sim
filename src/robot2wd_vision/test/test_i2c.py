"""HuskyLensI2C với bus giả: ghi khung lệnh, rồi đọc từng cụm 16 byte như thư viện Arduino chính thức."""
import pytest

from robot2wd_vision.huskylens_i2c import HuskyLensI2C
from robot2wd_vision.huskylens_protocol import Block, CMD_REQUEST_BLOCKS, CMD_REQUEST_KNOCK, CMD_RETURN_BLOCK, \
    CMD_RETURN_INFO, CMD_RETURN_OK, algorithm_frame, build_frame


class FakeBus:
    """Giống thiết bị thật: mỗi lệnh được ghi thì phản hồi tương ứng mới có để đọc."""

    def __init__(self, *responses):
        self.written, self.reads = [], 0
        self._responses = list(responses)
        self._data = bytearray()

    def write(self, data):
        self.written.append(bytes(data))
        if self._responses:
            self._data += self._responses.pop(0)

    def read(self, n):
        self.reads += 1
        chunk, self._data = bytes(self._data[:n]), self._data[n:]
        return chunk + bytes(n - len(chunk))  # hết dữ liệu: thiết bị trả 0x00


def _info(count):
    return build_frame(CMD_RETURN_INFO, bytes([count, 0, 2, 0, 7, 0, 0, 0, 0, 0]))


def _block(x, y, w, h, i):
    return build_frame(CMD_RETURN_BLOCK, b"".join(v.to_bytes(2, "little") for v in (x, y, w, h, i)))


def test_request_blocks_writes_the_request_and_decodes_two_tags():
    bus = FakeBus(_info(2) + _block(160, 120, 40, 40, 1) + _block(60, 100, 20, 22, 3))
    result = HuskyLensI2C(bus).request_blocks()
    assert bus.written == [build_frame(CMD_REQUEST_BLOCKS)]
    assert result.blocks == [Block(160, 120, 40, 40, 1), Block(60, 100, 20, 22, 3)]


def test_request_with_nothing_in_view_returns_empty_list():
    assert HuskyLensI2C(FakeBus(_info(0))).request_blocks().blocks == []


def test_knock_and_algorithm_expect_return_ok():
    bus = FakeBus(build_frame(CMD_RETURN_OK), build_frame(CMD_RETURN_OK))
    lens = HuskyLensI2C(bus)
    assert lens.knock() and lens.set_algorithm("tag_recognition")
    assert bus.written == [build_frame(CMD_REQUEST_KNOCK), algorithm_frame("tag_recognition")]


def test_no_response_times_out_instead_of_hanging():
    with pytest.raises(TimeoutError):
        HuskyLensI2C(FakeBus(), timeout=0.05).request_blocks()


def test_unknown_algorithm_is_rejected_before_writing():
    bus = FakeBus()
    with pytest.raises(ValueError, match="thuật toán"):
        HuskyLensI2C(bus).set_algorithm("teleport")
    assert bus.written == []
