"""HuskyLens với đường truyền giả, và SerialTransport qua một cổng nối tiếp ảo (pty)."""
import os
import pty
import threading
import tty

import pytest

from robot2wd_vision.huskylens_device import HuskyLens, SerialTransport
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
        return chunk


def _info(count):
    return build_frame(CMD_RETURN_INFO, bytes([count, 0, 2, 0, 7, 0, 0, 0, 0, 0]))


def _block(x, y, w, h, i):
    return build_frame(CMD_RETURN_BLOCK, b"".join(v.to_bytes(2, "little") for v in (x, y, w, h, i)))


def test_request_blocks_writes_the_request_and_decodes_two_tags():
    bus = FakeBus(_info(2) + _block(160, 120, 40, 40, 1) + _block(60, 100, 20, 22, 3))
    result = HuskyLens(bus).request_blocks()
    assert bus.written == [build_frame(CMD_REQUEST_BLOCKS)]
    assert result.blocks == [Block(160, 120, 40, 40, 1), Block(60, 100, 20, 22, 3)]


def test_request_with_nothing_in_view_returns_empty_list():
    assert HuskyLens(FakeBus(_info(0))).request_blocks().blocks == []


def test_knock_and_algorithm_expect_return_ok():
    bus = FakeBus(build_frame(CMD_RETURN_OK), build_frame(CMD_RETURN_OK))
    lens = HuskyLens(bus)
    assert lens.knock() and lens.set_algorithm("tag_recognition")
    assert bus.written == [build_frame(CMD_REQUEST_KNOCK), algorithm_frame("tag_recognition")]


def test_no_response_times_out_instead_of_hanging():
    with pytest.raises(TimeoutError):
        HuskyLens(FakeBus(), timeout=0.05).request_blocks()


def test_knock_retries_while_port_stays_open_for_k210_reboot():
    """CP2102N trên Linux có thể làm K210 khởi động lại ~3 s lúc open(): phải thử lại KNOCK mà không đóng cổng."""
    bus = FakeBus(b"", b"", b"", build_frame(CMD_RETURN_OK))
    lens = HuskyLens(bus, timeout=0.02)
    assert lens.knock(wait=0.5, retry_interval=0.01)
    assert bus.written == [build_frame(CMD_REQUEST_KNOCK)] * 4


def test_knock_with_wait_still_raises_timeout_if_device_never_replies():
    with pytest.raises(TimeoutError):
        HuskyLens(FakeBus(), timeout=0.02).knock(wait=0.06, retry_interval=0.01)


def test_unknown_algorithm_is_rejected_before_writing():
    bus = FakeBus()
    with pytest.raises(ValueError, match="thuật toán"):
        HuskyLens(bus).set_algorithm("teleport")
    assert bus.written == []


def test_serial_transport_talks_to_a_real_tty():
    """Đi qua pyserial thật trên pty ở 3000000 baud: phản hồi cũ còn trong bộ đệm phải bị bỏ, không lẫn vào lệnh mới."""
    master, slave = pty.openpty()
    tty.setraw(slave)
    lens = HuskyLens(SerialTransport(os.ttyname(slave)), timeout=1.0)
    os.write(master, _info(1) + _block(1, 1, 1, 1, 9))  # phản hồi tới trễ của một lệnh trước

    def device():
        assert os.read(master, 64) == build_frame(CMD_REQUEST_BLOCKS)
        reply = _info(1) + _block(160, 120, 40, 40, 2)
        os.write(master, reply[:7])  # khung bị cắt ngang giữa hai lần đọc
        os.write(master, reply[7:])
    t = threading.Thread(target=device, daemon=True)
    t.start()
    try:
        assert lens.request_blocks().blocks == [Block(160, 120, 40, 40, 2)]
        assert lens._t._ser.baudrate == 3000000 and not lens._t._ser.dtr and not lens._t._ser.rts
    finally:
        t.join(2)
        lens.close()
        os.close(master)
        os.close(slave)


def test_missing_port_raises_oserror():
    with pytest.raises(OSError):
        SerialTransport("/dev/khong_ton_tai")
