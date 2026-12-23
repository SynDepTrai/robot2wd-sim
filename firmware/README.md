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
(linorobot2_hardware commit `3d18632`, PlatformIO 6.2, ngày 2026-12-22): RAM 19%, Flash 7%. CI trên GitHub build lại mỗi lần push.
Cảnh báo duy nhất là cảnh báo cố ý về `COUNTS_PER_REV` chưa chốt bằng calibration. Test `src/robot2wd_description/test/test_firmware_config.py`
kiểm tra kích thước bánh, không trùng chân, encoder dùng 2 chân liền nhau.

**Đã kiểm chứng trên robot thật (23/12/2026, chạy pin LiPo 3S):** build bằng PlatformIO 6.2 trên Pi 4 (RAM 19,1%, Flash 7,5%), nạp lên Pico qua USB. `/odom/unfiltered`, `/imu/data` và `/cmd_vel` hoạt động qua `micro_ros_agent` ở `ROS_DOMAIN_ID=0`; thử PID với lệnh `+0,080 m/s` trong 2,5 s đạt `avg_vx = +0,0771 m/s` (96,4%), lệch ngang `y = -0,0009 m`, phanh dừng sạch về `0,0000 m/s`. Xem chi tiết tại `hardware/README.md`.

## Sơ đồ nối dây

Nối chung GND của Pico, L298N, 2 encoder, MPU6050 và pin. Sơ đồ này lấy từ mạch thật (bảng phần cứng chuẩn 22/12/2026, đã chạy 15/15 lượt).

| Chân Pico | Nối tới | Ghi chú |
|---|---|---|
| GP10 | L298N ENA | PWM motor trái (đã tháo jumper ENA) |
| GP11 | L298N IN1 | hướng motor trái |
| GP12 | L298N IN2 | hướng motor trái |
| GP13 | L298N IN3 | hướng motor phải |
| GP14 | L298N IN4 | hướng motor phải |
| GP15 | L298N ENB | PWM motor phải (đã tháo jumper ENB) |
| GP2, GP3 | encoder trái A (vàng), B (xanh lá) | nối thẳng |
| GP4, GP5 | encoder phải A (vàng), B (xanh lá) | nối thẳng |
| GP0 (SDA), GP1 (SCL) | MPU6050 SDA, SCL | địa chỉ 0x68; mặt ngửa, mũi tên +Y hướng đầu xe |
| Chân 36 (3V3 OUT) | nguồn 2 encoder và MPU6050 | **không** cấp 5 V cho encoder: chân Pico chỉ chịu 3,3 V |
| USB | Raspberry Pi 4 | cáp USB-A → USB-C **có truyền dữ liệu** |

Motor 1 là bánh **trái**, motor 2 là bánh **phải** (nhìn từ sau robot, đầu robot hướng về phía trước).
Firmware vẫn khởi tạo motor/encoder 3 và 4 trên GP16–21 và GP6/7, GP26/27; để trống các chân đó.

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

**Lưu ý với mạch GY-521 / MPU6050 clone:** một số module MPU6050 trên Shopee có thanh ghi `WHO_AM_I` khác `0x34` khiến `default_imu.h` báo `IMU init failed` dù `i2cdetect` vẫn thấy `0x68`. Áp patch `hardware/patches/default_imu_mpu6050_clone.patch` vào `linorobot2_hardware/firmware/lib/imu/default_imu.h` trước khi build.

## Hiệu chỉnh (bắt buộc trước khi chạy ROS)

1. **Chiều quay motor và encoder** (kê robot lên để bánh không chạm đất):

   ```bash
   cd linorobot2_hardware/test_motors && ROS_DISTRO=jazzy pio run -e pico -t upload && pio device monitor -b 921600
   ```

   Trên xe thật (đã kiểm chứng ngày 23/12/2026 với `rp2040-encoder-library`), file cấu hình đặt `MOTOR1_ENCODER_INV false` và `MOTOR2_ENCODER_INV true`. Mỗi motor phải quay **tiến** trước và encoder phải đếm **dương** khi tiến. Sai chiều motor thì đổi `MOTORx_INV`;
   sai dấu encoder thì đổi `MOTORx_ENCODER_INV`.
2. **Số xung encoder trên một vòng bánh** (`COUNTS_PER_REV`): giá trị 1980 trong file đã đo trên xe
   (đếm 4x; 495 ở chế độ 1x). Chốt lại cho từng bánh bằng công cụ calibration:

   ```bash
   cd linorobot2_hardware/calibration && ROS_DISTRO=jazzy pio run -e pico -t upload && pio device monitor -b 921600
   ```

   Gõ `sample`, đọc số xung từng bánh, điền vào `COUNTS_PER_REV1/2`, đặt `COUNTS_PER_REV_CALIBRATED 1` rồi nạp lại firmware.
   Đo lại `MOTOR_POWER_MEASURED_VOLTAGE` bằng đồng hồ vạn năng trước bước này.
3. **IMU:** `test_sensors` quét bus I2C và in gia tốc/con quay. Khi quay robot ngược chiều kim đồng hồ (nhìn từ trên xuống)
   thì vận tốc góc Z phải **dương**. Muốn chạy thử lần đầu không có IMU thì comment `USE_MPU6050_IMU`
   (firmware sẽ không phát `/imu/data`, EKF vẫn chạy chỉ với encoder).

Bước tiếp theo trên Pi: `docs/bringup.md`.
