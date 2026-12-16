"""Đọc HuskyLens qua I2C trên Raspberry Pi (bus 1: SDA = GPIO2 chân 3, SCL = GPIO3 chân 5).

Cách đọc giống thư viện Arduino chính thức (HUSKYLENS.h): ghi khung lệnh vào địa chỉ 0x32, rồi đọc từng cụm 16 byte
và đưa qua bộ dò khung cho tới khi đủ phản hồi hoặc hết thời gian chờ.
HuskyLens phải được chọn "Protocol Type: I2C" trong menu cài đặt của nó.
"""
import time

from robot2wd_vision.huskylens_protocol import (CMD_REQUEST_BLOCKS, CMD_REQUEST_KNOCK, CMD_RETURN_INFO, CMD_RETURN_OK,
                                                I2C_ADDRESS, FrameParser, algorithm_frame, build_frame, decode_result)


class SMBusTransport:
    """Bus I2C thật (gói python3-smbus2). Import trễ để test và mô phỏng chạy được trên máy không có I2C."""

    def __init__(self, bus=1, address=I2C_ADDRESS):
        from smbus2 import SMBus, i2c_msg
        self._bus, self._msg, self._addr = SMBus(bus), i2c_msg, address

    def write(self, data):
        self._bus.i2c_rdwr(self._msg.write(self._addr, list(data)))

    def read(self, n):
        msg = self._msg.read(self._addr, n)
        self._bus.i2c_rdwr(msg)
        return bytes(msg)

    def close(self):
        self._bus.close()


class HuskyLensI2C:
    def __init__(self, transport, timeout=0.1, read_size=16):
        self._t, self.timeout, self.read_size = transport, timeout, read_size

    def _transact(self, frame, done):
        """Ghi `frame`, đọc cho tới khi done(frames) trả về kết quả khác None; quá timeout thì ném TimeoutError."""
        self._t.write(frame)
        parser, frames = FrameParser(), []
        deadline = time.monotonic() + self.timeout
        while True:
            frames += parser.feed(self._t.read(self.read_size))
            result = done(frames)
            if result is not None:
                return result
            if time.monotonic() > deadline:
                raise TimeoutError("HuskyLens không phản hồi (kiểm tra dây I2C và chế độ 'Protocol Type: I2C')")

    @staticmethod
    def _ok(frames):
        return True if any(f.command == CMD_RETURN_OK for f in frames) else None

    def knock(self) -> bool:
        return self._transact(build_frame(CMD_REQUEST_KNOCK), self._ok)

    def set_algorithm(self, name: str) -> bool:
        return self._transact(algorithm_frame(name), self._ok)

    def request_blocks(self):
        def done(frames):
            start = next((i for i, f in enumerate(frames) if f.command == CMD_RETURN_INFO), None)
            if start is None:
                return None
            count = frames[start].data[0] | (frames[start].data[1] << 8)
            if len(frames) - start - 1 < count:
                return None
            return decode_result(frames[start:])
        return self._transact(build_frame(CMD_REQUEST_BLOCKS), done)
