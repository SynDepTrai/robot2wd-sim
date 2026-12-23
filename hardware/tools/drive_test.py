"""Script test phần cứng trực tiếp (MicroPython trên Pico, không cần ROS 2).

Chạy trên Pi 4 qua SSH (nhớ thêm cờ -t):
  ssh -t ubuntu@<pi-ip> "python3 ~/robot2wd-sim/hardware/tools/drive_test.py"

Tính năng:
  - Giữ W/S/A/D để lái liên tục, thả tay tự dừng sau 0.6s và in số xung encoder Trái/Phải.
  - Nhấn Space phanh dừng ngay lập tức (xả sạch hàng đợi phím).
  - Kiểm tra địa chỉ I2C của MPU6050 (0x68) trên GP0/GP1.
"""
import os, sys, time, tty, termios, select

DEV = "/dev/ttyACM0"
os.system(f"stty -F {DEV} 115200 raw -echo -hupcl")
fd = os.open(DEV, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)


def run_pico(code, timeout=1.5):
    os.write(fd, code.encode() + b"\x04")
    buf, t0 = b"", time.time()
    while time.time() - t0 < timeout:
        if select.select([fd], [], [], 0.02)[0]:
            buf += os.read(fd, 4096)
            if buf.endswith(b"\x04>"):
                break
    return buf.decode(errors="ignore").replace("\x04>", "").replace("\x04", " ").replace("OK", "", 1).strip()


os.write(fd, b"\x03\x03\x01")
time.sleep(0.25)
while select.select([fd], [], [], 0.05)[0]:
    os.read(fd, 4096)

setup = """
from machine import Pin, PWM, I2C
ena, enb = PWM(Pin(10)), PWM(Pin(15))
ena.freq(1000); enb.freq(1000)
in1, in2 = Pin(11, Pin.OUT), Pin(12, Pin.OUT)
in3, in4 = Pin(13, Pin.OUT), Pin(14, Pin.OUT)
la, lb = Pin(2, Pin.IN, Pin.PULL_UP), Pin(3, Pin.IN, Pin.PULL_UP)
ra, rb = Pin(4, Pin.IN, Pin.PULL_UP), Pin(5, Pin.IN, Pin.PULL_UP)
tl = tr = 0
def on_l(p):
    global tl; tl += 1 if la.value() != lb.value() else -1
def on_r(p):
    global tr; tr += 1 if ra.value() != rb.value() else -1
la.irq(trigger=Pin.IRQ_RISING | Pin.IRQ_FALLING, handler=on_l)
ra.irq(trigger=Pin.IRQ_RISING | Pin.IRQ_FALLING, handler=on_r)
def drive(ld, rd, duty=34000):
    in1.value(ld > 0); in2.value(ld < 0); ena.duty_u16(duty if ld else 0)
    in3.value(rd > 0); in4.value(rd < 0); enb.duty_u16(duty if rd else 0)
def stop():
    global tl, tr
    drive(0, 0, 0)
    print(f"Xung -> Trai={tl} | Phai={tr}")
    tl = tr = 0
print("IMU I2C:", [hex(a) for a in I2C(0, sda=Pin(0), scl=Pin(1)).scan()])
"""
print("Ket noi Pico:", run_pico(setup))
print("=== LAI XE QUA PI 4 (MICROPYTHON HARDWARE TEST) ===")
print("Giu W=Tien | S=Lui | A=Trai | D=Phai | Tha tay tu dung (~0.6s) | Space=PHANH NGAY | Q=Thoat")

CMDS = {
    "w": ("TIEN", "drive(1, 1)"),
    "s": ("LUI",  "drive(-1, -1)"),
    "a": ("TRAI", "drive(-1, 1)"),
    "d": ("PHAI", "drive(1, -1)"),
}

stdin_fd = sys.stdin.fileno()
old = termios.tcgetattr(stdin_fd)
cur = None
last_key = 0.0
HOLD_TIMEOUT = 0.60

try:
    tty.setraw(stdin_fd)
    while True:
        ready, _, _ = select.select([stdin_fd], [], [], 0.05)
        if ready:
            raw = os.read(stdin_fd, 1024).decode(errors="ignore").lower()
            if "q" in raw or "\x03" in raw:
                out = run_pico("stop()")
                print(f"\r\n[THOAT] {out}")
                break
            if " " in raw:
                out = run_pico("stop()")
                cur = None
                print(f"\r\n[DUNG NGAY] {out}")
                continue
            ch = raw[-1]
            if ch in CMDS:
                last_key = time.monotonic()
                if cur != ch:
                    label, cmd = CMDS[ch]
                    run_pico(cmd)
                    cur = ch
                    print(f"\r\n[{label}] dang chay... (Space=Phanh ngay)", end="", flush=True)
        elif cur is not None and (time.monotonic() - last_key) > HOLD_TIMEOUT:
            out = run_pico("stop()")
            cur = None
            print(f"\r\n[TU DUNG] {out}")
finally:
    try:
        run_pico("stop()")
    except Exception:
        pass
    termios.tcsetattr(stdin_fd, termios.TCSADRAIN, old)
    os.close(fd)
    print("\nDa dung xe an toan!")
