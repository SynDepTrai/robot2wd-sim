# Firmware Pico cho robot2wd

Robot dùng firmware **linorobot2_hardware** (nhánh `jazzy`) trên Raspberry Pi Pico. Repo này không chứa firmware;
chỉ có file cấu hình `robot2wd_pico_config.h` để chép vào linorobot2_hardware.

**Đã kiểm chứng bằng cách đọc mã nguồn linorobot2_hardware (nhánh jazzy):**
- Firmware phát `/odom/unfiltered` (frame `odom` → `base_footprint`) và nhận `/cmd_vel`.
- MPU6050 không có từ kế nên firmware tự bật `USE_FAKE_MAG` và phát thẳng `/imu/data` (frame `imu_link`).
  Khớp với EKF và `real.launch.py` của repo này.
- `USE_GENERIC_2_IN_MOTOR_DRIVER` là chế độ cho L298N: 2 chân hướng (IN1/IN2) + 1 chân PWM vào ENA/ENB.
  Vì vậy **phải tháo jumper ENA/ENB**; checklist trong BOM là đúng.
- Firmware mở `Serial` ở 921600 baud; `real.launch.py` chạy micro-ROS agent với `--baudrate 921600`.
- Robot dừng nếu không nhận `/cmd_vel` trong 200 ms.

**Đã build:** firmware và các công cụ `test_motors`, `calibration`, `test_sensors` build thành công cho Pico với cấu hình này
(linorobot2_hardware commit `3d18632`, PlatformIO 6.2, ngày 2026-12-16): RAM 19%, Flash 7%. CI trên GitHub build lại mỗi lần push.
Cảnh báo duy nhất là cảnh báo cố ý về `COUNTS_PER_REV` chưa đo. Test `src/robot2wd_description/test/test_firmware_config.py`
kiểm tra kích thước bánh, không trùng chân, encoder dùng 2 chân liền nhau.

**Chưa kiểm chứng:** chạy trên Pico thật (nạp, encoder, motor, IMU).

## Sơ đồ nối dây

Nối chung GND của Pico, L298N, TXS0108E, MPU6050 và pin.

| Chân Pico | Nối tới | Ghi chú |
|---|---|---|
| GP10 | L298N ENA | PWM motor trái (đã tháo jumper ENA) |
| GP11 | L298N IN1 | hướng motor trái |
| GP12 | L298N IN2 | hướng motor trái |
| GP13 | L298N ENB | PWM motor phải (đã tháo jumper ENB) |
| GP14 | L298N IN3 | hướng motor phải |
| GP15 | L298N IN4 | hướng motor phải |
| GP6, GP7 | TXS0108E (phía A, 3,3 V) ← encoder trái A, B (phía B, 5 V) | OE nối VA = 3,3 V |
| GP8, GP9 | TXS0108E ← encoder phải A, B | |
| GP4 (SDA), GP5 (SCL) | MPU6050 SDA, SCL | MPU6050 cấp 3,3 V từ Pico |
| USB | Raspberry Pi 4 | cáp USB-A → USB-C **có truyền dữ liệu** |

Motor 1 là bánh **trái**, motor 2 là bánh **phải** (nhìn từ sau robot, đầu robot hướng về phía trước).
Firmware vẫn khởi tạo motor/encoder 3 và 4 trên GP16–21 và GP2/3, GP26/27; để trống các chân đó.

## Nạp firmware (làm trên laptop)

```bash
pip install platformio
```

```bash
git clone -b jazzy https://github.com/linorobot/linorobot2_hardware.git
```

```bash
cp robot2wd-sim/firmware/robot2wd_pico_config.h linorobot2_hardware/config/custom/pico_config.h
```

```bash
cd linorobot2_hardware/firmware && ROS_DISTRO=jazzy pio run -e pico -t upload
```

`ROS_DISTRO=jazzy` là bắt buộc (`micro_ros_platformio` đọc biến này). Lần build đầu mất vài phút vì phải biên dịch micro-ROS.
Lần nạp đầu: giữ nút BOOTSEL trên Pico khi cắm USB (Pico hiện như ổ đĩa `RPI-RP2`), rồi chạy lệnh upload.

## Hiệu chỉnh (bắt buộc trước khi chạy ROS)

1. **Chiều quay motor và encoder** (kê robot lên để bánh không chạm đất):

   ```bash
   cd linorobot2_hardware/test_motors && ROS_DISTRO=jazzy pio run -e pico -t upload && pio device monitor -b 921600
   ```

   Mỗi motor phải quay **tiến** trước và encoder phải đếm **dương** khi tiến. Sai chiều motor thì đổi `MOTORx_INV`;
   sai dấu encoder thì đổi `MOTORx_ENCODER_INV`.
2. **Số xung encoder trên một vòng bánh** (`COUNTS_PER_REV`): giá trị 6600 trong file chỉ là giả định
   (11 xung Hall × tỉ số hộp số ~150 × 4). Đo đúng bằng công cụ calibration:

   ```bash
   cd linorobot2_hardware/calibration && ROS_DISTRO=jazzy pio run -e pico -t upload && pio device monitor -b 921600
   ```

   Gõ `sample`, đọc số xung từng bánh, điền vào `COUNTS_PER_REV1/2`, đặt `COUNTS_PER_REV_CALIBRATED 1` rồi nạp lại firmware.
   Đo lại `MOTOR_POWER_MEASURED_VOLTAGE` bằng đồng hồ vạn năng trước bước này.
3. **IMU:** `test_sensors` quét bus I2C và in gia tốc/con quay. Khi quay robot ngược chiều kim đồng hồ (nhìn từ trên xuống)
   thì vận tốc góc Z phải **dương**. Muốn chạy thử lần đầu không có IMU thì comment `USE_MPU6050_IMU`
   (firmware sẽ không phát `/imu/data`, EKF vẫn chạy chỉ với encoder).

Bước tiếp theo trên Pi: `docs/bringup.md`.
