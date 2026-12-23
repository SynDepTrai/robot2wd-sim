"""Đọc HuskyLens qua cổng USB của nó (chip CP2102N, hiện trên Pi như một cổng nối tiếp).

Khung lệnh giống hệt giao thức chính thức (UART/I2C dùng chung): ghi khung lệnh, đọc và đưa qua bộ dò khung
cho tới khi đủ phản hồi hoặc hết thời gian chờ.
"""
import time

from robot2wd_vision.huskylens_protocol import (CMD_REQUEST_BLOCKS, CMD_REQUEST_KNOCK, CMD_RETURN_INFO, CMD_RETURN_OK,
                                                FrameParser, algorithm_frame, build_frame, decode_result)


class SerialTransport:
    """Cổng USB thật (gói python3-serial). Đã thử trên thiết bị: 3000000 baud, DTR và RTS phải tắt."""

    def __init__(self, port, baudrate=3000000):
        import serial
        self._ser = serial.Serial(baudrate=baudrate, timeout=0.01, write_timeout=0.5, exclusive=True)
        self._ser.dtr = self._ser.rts = False  # đặt trước khi mở để cổng không bật hai chân này
        self._ser.port = port
        self._ser.open()

    def write(self, data):
        self._ser.reset_input_buffer()  # bỏ phản hồi tới trễ của lệnh trước
        self._ser.write(data)

    def read(self, n):
        return self._ser.read(min(n, max(1, self._ser.in_waiting)))  # có byte nào lấy byte đó, tối đa chờ 10 ms

    def close(self):
        self._ser.close()


class HuskyLens:
    def __init__(self, transport, timeout=0.1, read_size=256):
        self._t, self.timeout, self.read_size = transport, timeout, read_size

    def _transact(self, frame, done, timeout=None):
        """Ghi `frame`, đọc cho tới khi done(frames) trả về kết quả khác None; quá timeout thì ném TimeoutError."""
        self._t.write(frame)
        parser, frames = FrameParser(), []
        deadline = time.monotonic() + (self.timeout if timeout is None else timeout)
        while True:
            frames += parser.feed(self._t.read(self.read_size))
            result = done(frames)
            if result is not None:
                return result
            if time.monotonic() > deadline:
                raise TimeoutError("HuskyLens không phản hồi (kiểm tra cáp USB, baud và Protocol Type trong menu)")

    def close(self):
        self._t.close()

    @staticmethod
    def _ok(frames):
        return True if any(f.command == CMD_RETURN_OK for f in frames) else None

    def knock(self, wait: float = 0.0, retry_interval: float = 0.25) -> bool:
        """Gửi KNOCK. Khi wait > 0, giữ nguyên cổng mở và thử lại tới hết thời gian chờ
        (mở cổng CP2102N trên Linux có thể nháy DTR/RTS làm chip K210 khởi động lại ~3 s)."""
        deadline = time.monotonic() + max(0.0, wait)
        while True:
            try:
                return self._transact(build_frame(CMD_REQUEST_KNOCK), self._ok)
            except TimeoutError:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise
                time.sleep(min(retry_interval, remaining))

    def set_algorithm(self, name: str, timeout: float = 2.0) -> bool:
        """Đổi thuật toán AI (K210 nạp model mất ~0.9 s nên cần timeout dài hơn self.timeout)."""
        return self._transact(algorithm_frame(name), self._ok, timeout=max(self.timeout, timeout))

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
