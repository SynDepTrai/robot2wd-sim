# Hồ Sơ Phần Cứng Hoàn Chỉnh — Robot Tự Hành 2WD (`Pi 4 + Pico + RPLIDAR A1M8 + HuskyLens`)

Thư mục này tổng hợp toàn bộ tài liệu phần cứng, bản vẽ cắt laser 1:1, sơ đồ đấu dây, bảng chi phí thực tế, bản vá firmware và công cụ test thực chiến đã được **lắp ráp và kiểm chứng chạy thật 100% trên Pin LiPo 3S**.

---

## 1. Kiến trúc phần cứng tổng thể

| Lớp | Linh kiện chuẩn đã lắp & nghiệm thu |
| :--- | :--- |
| **Khung cơ khí 2 tầng** | 2 tấm Mica Đài Loan đúc trong suốt `200 × 250 mm` (`R10`): Tầng 1 dày `5 mm`, Tầng 2 dày `3 mm`, `6×` trụ đồng `M3×50 mm`. |
| **Truyền động** | `2×` Động cơ `GA25-370 12V 130 RPM` (Hall Encoder 6 dây, `1980` xung/vòng ở chế độ `4×`) + `2×` gá `[G21]` + `2×` bánh `65 mm` kèm khớp `4 mm` `[S61]` + `1×` bánh mắt trâu `CY-15A` (kê trụ `30 mm`). |
| **Máy tính chính** | `Raspberry Pi 4 Model B 4GB (Rev 1.4)` chạy `Ubuntu Server 24.04.5 LTS (64-bit)` + `ROS 2 Jazzy` (`micro_ros_agent`, `sllidar_ros2`, `Nav2`, `slam_toolbox`, `robot_localization`). |
| **Vi điều khiển & Driver** | `Raspberry Pi Pico RP2040 (Type-C)` nạp firmware `linorobot2_hardware` (`micro-ROS Jazzy`) + mạch cầu H `L298N (HW-095)` (`USE_GENERIC_2_IN_MOTOR_DRIVER`, **đã tháo 2 jumper `ENA/ENB`**, giữ `5V-EN`). |
| **Cảm biến** | IMU 6 trục `MPU6050 (GY-521)` (`I2C0 0x68`) + Camera AI `DFRobot HuskyLens (SEN0305, chip K210)` (`Tag Recognition`, cắm Micro-USB `3000000` baud) + vị trí chờ `RPLIDAR A1M8` (`4× M2.5×6 mm`, có sẵn adapter USB `CP2102`). |
| **Khối nguồn & Bảo vệ** | `Pin LiPo 3S 2200mAh 45C XT60` → Cầu chì ống `10A` → Công tắc `KCD4 15A` → Domino `10A` → chia `12V` cho `L298N` & `5V 5A` qua Buck `XY-3606` (+ tụ lọc `1000µF 25V`, cổng `USB-A`) cấp cho `Pi 4`. Còi báo áp `BX100` đặt ngưỡng **`3.6V/cell`** (`10.8V`); sạc cân bằng `Imax B3 10W`. |

---

## 2. Bản vẽ cắt Laser 1:1 & Tọa độ chuẩn ROS (`base_link`)

- **File DXF (tỉ lệ 1:1, đơn vị `mm`):**
  - Tầng 1 (`5 mm`): [`cad/tang1_5mm_200x250.dxf`](cad/tang1_5mm_200x250.dxf)
  - Tầng 2 (`3 mm`): [`cad/tang2_3mm_200x250.dxf`](cad/tang2_3mm_200x250.dxf)
  - Ảnh xem trước: [`cad/ban_ve_cat_laser_preview.png`](cad/ban_ve_cat_laser_preview.png)
- **Tọa độ thực tế theo gốc `base_link` (tâm trục 2 bánh chính, cách đuôi xe `75 mm`):**
  - Thân xe: đuôi `x = -0.075 m`, đầu `x = +0.175 m` (`chassis_center_x = +0.050 m`).
  - Footprint (bao gồm bánh nhô ngang): `[[0.175, 0.13], [0.175, -0.13], [-0.075, -0.13], [-0.075, 0.13]]`.
  - Tâm `RPLIDAR A1M8` (4 lỗ `M2.5` ở `Y = 200 mm` từ đuôi): **`lidar_x = +0.125 m`**, `lidar_height ≈ 0.15 m`.
  - `HuskyLens` (mũi trước Tầng 1, thấp hơn mặt quét LiDAR): **`huskylens_x ≈ +0.17 m`**, `huskylens_height ≈ 0.085 m`.
  - Bánh mắt trâu `CY-15A`: `caster_x ≈ +0.15 m`.

---

## 3. Sơ đồ chân `Raspberry Pi Pico` (đã test chạy thực tế)

> **Lưu ý quan trọng:** Encoder `GA25-370` chạy trực tiếp `3.3V` từ `Pico Pin 36` (**đã bỏ `TXS0108E`** — tuyệt đối không cấp `5V` vào encoder khi nối thẳng chân GPIO `Pico`).

| Tín hiệu | Chân `Pico` | Cấu hình trong `firmware/robot2wd_pico_config.h` |
| :--- | :---: | :--- |
| `MPU6050 SDA / SCL` (`I2C0 0x68`) | `GP0` / `GP1` | `SDA_PIN 0`, `SCL_PIN 1` (`imu_yaw: -1.5708` do mũi tên `+Y` hướng đầu xe) |
| Encoder Bánh Trái (`A / B`) | `GP2` / `GP3` | `MOTOR1_ENCODER_A 2`, `MOTOR1_ENCODER_B 3`, **`MOTOR1_ENCODER_INV false`** |
| Encoder Bánh Phải (`A / B`) | `GP4` / `GP5` | `MOTOR2_ENCODER_A 4`, `MOTOR2_ENCODER_B 5`, **`MOTOR2_ENCODER_INV true`** |
| Motor Trái (`ENA / IN1 / IN2`) | `GP10` / `GP11` / `GP12` | `MOTOR1_PWM 10`, `MOTOR1_IN_A 11`, `MOTOR1_IN_B 12` |
| Motor Phải (`IN3 / IN4 / ENB`) | `GP13` / `GP14` / `GP15` | `MOTOR2_IN_A 13`, `MOTOR2_IN_B 14`, **`MOTOR2_PWM 15`** |
| Mát chung `GND` | `Pin 3` & `Pin 18` | Nối chung `GND` giữa `Pico`, `MPU6050`, `2 Encoder`, `L298N` và `Domino` |

---

## 4. Bộ sơ đồ đấu dây & lắp ráp trực quan

| Sơ đồ | File |
| :--- | :--- |
| Khối nguồn `12V / 5V` & bảo vệ | [`diagrams/so_do_dau_day_nguon_12v_5v.png`](diagrams/so_do_dau_day_nguon_12v_5v.png) |
| Tín hiệu `Pico 3.3V` (`IMU + 2 Encoder + L298N`) | [`diagrams/so_do_dau_day_tin_hieu_3v3_sieu_gon.png`](diagrams/so_do_dau_day_tin_hieu_3v3_sieu_gon.png) |
| Sắp xếp hoàn chỉnh Tầng 1 (gồm `HuskyLens`) | [`diagrams/so_do_sap_xep_tang1_hoan_chinh_final.png`](diagrams/so_do_sap_xep_tang1_hoan_chinh_final.png) |
| Sắp xếp Tầng 2 (`Pi 4 + KCD4 + RPLIDAR A1M8`) | [`diagrams/bo_tri_tang2_chieu_chuan.png`](diagrams/bo_tri_tang2_chieu_chuan.png) |
| Lắp bộ gá chữ U + ốc đệm `M3` cho `HuskyLens` | [`diagrams/huong_dan_lap_full_bo_huskylens_box.png`](diagrams/huong_dan_lap_full_bo_huskylens_box.png) |
| Lộ trình hoàn thiện robot toàn tập | [`diagrams/lo_trinh_hoan_thien_robot_toan_tap.png`](diagrams/lo_trinh_hoan_thien_robot_toan_tap.png) |

---

## 5. Các bài học thực chiến & bản vá đã kiểm chứng trên xe thật

1. **`HuskyLens (SEN0305)` qua Micro-USB (`CP2102N`):**
   - Giao tiếp **CHỈ chạy ở `3000000` baud** với **`DTR=False, RTS=False`**.
   - Khi Linux `cp210x` mở cổng, chip K210 mất **`~0.72 s`** để sẵn sàng nhận `KNOCK` và **`~0.91 s`** để nạp model `tag_recognition` → đã vá `knock(wait=4.0)` và `set_algorithm(..., timeout=2.0)` trong `robot2wd_vision/huskylens_device.py`.
   - Cùng `VID:PID = 10c4:ea60` với adapter `RPLIDAR A1M8` → đã tách cứng bằng `ATTRS{serial}` trong `scripts/udev/99-robot2wd.rules`.
2. **Chip `GY-521 (MPU6050)` bản tương thích (clone) trong `linorobot2_hardware`:**
   - `i2cdetect` nhận `0x68` nhưng `MPU6050::testConnection()` kiểm tra cứng `getDeviceID() == 0x34` gây lỗi `IMU init failed`.
   - Áp bản vá [`patches/default_imu_mpu6050_clone.patch`](patches/default_imu_mpu6050_clone.patch) vào `linorobot2_hardware/firmware/lib/imu/default_imu.h` trước khi build firmware.
3. **Đồng bộ `ROS_DOMAIN_ID=0`:**
   - Firmware `linorobot2_hardware` mặc định tạo participant trên `ROS_DOMAIN_ID=0` → đã đồng bộ `scripts/env.sh` và `scripts/robot2wd.default` về `0`.
4. **Công cụ test phần cứng độc lập (MicroPython):**
   - [`tools/drive_test.py`](tools/drive_test.py): lái trực tiếp qua SSH bằng `W/A/S/D`, thả tay tự dừng sau `0.6 s`, nhấn `Space` phanh cứng tức thì (không bị nghẽn hàng đợi phím).

---

## 6. Kết quả nghiệm thu thực tế trên Pin LiPo 3S (`23/12/2026`)

| Hạng mục kiểm thử (ROS 2 Jazzy thật trên `Pi 4`) | Kết quả đo thực tế |
| :--- | :--- |
| `pytest` trên `Pi 4` (`vision` + `description` + `apps`) | **`117 / 118` đạt** *(1 test biểu đồ thiếu `matplotlib` không dùng trên xe)* |
| Cổng `udev` cố định | `/dev/robot2wd_pico -> ttyACM0`, `/dev/robot2wd_huskylens -> ttyUSB0` |
| `HuskyLens` (`ros2 run robot2wd_vision huskylens_node`) | Kết nối `tag_recognition` OK, phát `/huskylens/detections` `10 Hz` |
| `MPU6050` (`/imu/data`) | `acc = (0.46, 0.30, 9.84) m/s²`, `gyro ≈ 0.00` |
| Bám tốc độ PID (`/cmd_vel = +0.0800 m/s` trong `2.5 s`) | **`avg_vx = +0.0771 m/s` (`96.4%`)**, `y = -0.0009 m`, `wz = -0.0046 rad/s`, phanh về `0.0000 m/s` |
| Nhiệt độ & nguồn `Pi 4` khi chạy tải toàn phần | CPU **`37.0°C`**, **`0` cảnh báo sụt áp / quá dòng USB** (`dmesg` sạch) |

Xem bảng kê chi phí thực tế đầy đủ (`4.966.492₫`) tại [`BOM_CHI_PHI.md`](BOM_CHI_PHI.md).
