<div align="center">

# 🤖 Robot Tự Hành 2WD — ROS 2 Jazzy (Pi 4 + Pico + RPLIDAR A1M8 + HuskyLens)

**Hệ thống robot 2 bánh vi sai trọn gói từ phần cứng đến phần mềm: CAD cắt laser 1:1, sơ đồ đấu dây, firmware micro-ROS trên Pico, mô phỏng Gazebo Harmonic, SLAM, Nav2 và xác nhận trạm bằng AI HuskyLens.**

![ROS 2 Jazzy](https://img.shields.io/badge/ROS%202-Jazzy-22314E?logo=ros&logoColor=white)
![Gazebo Harmonic](https://img.shields.io/badge/Gazebo-Harmonic-F58113)
![Hardware](https://img.shields.io/badge/Hardware-Pi%204%20%2B%20Pico%20RP2040-C51A4A?logo=raspberrypi&logoColor=white)
![Firmware](https://img.shields.io/badge/Firmware-micro--ROS-00979D)
![Status](https://img.shields.io/badge/Real%20Robot-Verified%20on%20LiPo%203S-2EA44F)

[Hồ sơ phần cứng](hardware/README.md) · [Bảng chi phí (BOM)](hardware/BOM_CHI_PHI.md) · [Firmware Pico](firmware/README.md) · [Chạy robot thật](docs/bringup.md) · [HuskyLens AI](docs/huskylens.md) · [Báo cáo đánh giá](docs/results/report.md)

</div>

---

## 🧭 Đọc nhanh theo nhu cầu

| Bạn cần xem gì? | Đi tới |
| :--- | :--- |
| **Bản vẽ cắt laser DXF, sơ đồ đấu dây 12V/5V/3.3V, kết quả test thật** | [`hardware/README.md`](hardware/README.md) |
| **Bảng kê linh kiện & đối soát chi phí thực tế (`4.966.492₫`)** | [`hardware/BOM_CHI_PHI.md`](hardware/BOM_CHI_PHI.md) |
| **Nạp firmware `linorobot2_hardware` lên Pico & bản vá MPU6050 clone** | [`firmware/README.md`](firmware/README.md) |
| **Hướng dẫn đưa code lên Raspberry Pi 4 & chạy thực tế từng bước** | [`docs/bringup.md`](docs/bringup.md) |
| **Cấu hình camera AI HuskyLens (xác nhận AprilTag tại trạm tuần tra)** | [`docs/huskylens.md`](docs/huskylens.md) |
| **Số liệu & biểu đồ đánh giá Nav2 / UMBmark / EKF trong mô phỏng** | [`docs/results/report.md`](docs/results/report.md) |

---

## 🏗️ Kiến trúc hệ thống

```mermaid
flowchart LR
  subgraph T2["Tầng 2 — Điều hướng & Cảm biến cao cấp"]
    PI["Raspberry Pi 4 (4GB)<br/>Ubuntu 24.04 + ROS 2 Jazzy<br/>EKF · SLAM · Nav2 · Patrol"]
    LIDAR["RPLIDAR A1M8<br/>/dev/robot2wd_lidar"]
    CAM["HuskyLens AI (K210)<br/>/dev/robot2wd_huskylens<br/>3 Mbps USB"]
    LIDAR -->|"/scan"| PI
    CAM -->|"/huskylens/detections"| PI
  end

  subgraph T1["Tầng 1 — Truyền động & Nguồn LiPo 3S"]
    PICO["Raspberry Pi Pico<br/>micro-ROS (921600 baud)<br/>/dev/robot2wd_pico"]
    L298N["L298N (đã tháo jumper)<br/>2× GA25-370 130 RPM"]
    ENC["2× Hall Encoder (3.3V)<br/>1980 xung/vòng"]
    IMU["MPU6050 (I2C 0x68)"]
    PWR["LiPo 3S 2200mAh<br/>Cầu chì 10A · Buck 5V 5A"]
    PICO -->|"PWM + DIR"| L298N
    ENC -->|"GP2-GP5"| PICO
    IMU -->|"GP0-GP1"| PICO
    PWR -.->|"12V / 5V"| L298N
    PWR -.->|"5V 5A"| PI
  end

  PI <-->|"/cmd_vel · /odom/unfiltered · /imu/data"| PICO
```

### Hình ảnh bố trí phần cứng 2 tầng

<table>
  <tr>
    <td align="center" width="50%">
      <img src="hardware/diagrams/so_do_sap_xep_tang1_hoan_chinh_final.png" alt="Bố trí Tầng 1" width="100%" /><br/>
      <sub><b>Tầng 1 (Mica 5 mm):</b> Pin LiPo 3S, L298N, Buck 5V, Pico, MPU6050, HuskyLens</sub>
    </td>
    <td align="center" width="50%">
      <img src="hardware/diagrams/bo_tri_tang2_chieu_chuan.png" alt="Bố trí Tầng 2" width="100%" /><br/>
      <sub><b>Tầng 2 (Mica 3 mm):</b> Raspberry Pi 4, công tắc tổng KCD4, vị trí RPLIDAR A1M8</sub>
    </td>
  </tr>
</table>

<details>
<summary>📐 Xem thêm: Bản vẽ cắt laser 1:1 & Sơ đồ đấu dây nguồn / tín hiệu</summary>

<table>
  <tr>
    <td align="center" width="50%">
      <img src="hardware/cad/ban_ve_cat_laser_preview.png" alt="Bản vẽ cắt laser DXF" width="100%" /><br/>
      <sub>File DXF 1:1 tại <code>hardware/cad/</code></sub>
    </td>
    <td align="center" width="50%">
      <img src="hardware/diagrams/so_do_dau_day_nguon_12v_5v.png" alt="Sơ đồ nguồn 12V/5V" width="100%" /><br/>
      <sub>Sơ đồ nguồn 12V/5V & bảo vệ (xem đủ 6 sơ đồ ở <code>hardware/diagrams/</code>)</sub>
    </td>
  </tr>
</table>

</details>

---

## ✅ Kết quả kiểm chứng

### 1. Nghiệm thu trên robot thật (Pin LiPo 3S — 23/12/2026)

| Hạng mục kiểm thử (ROS 2 Jazzy trên Pi 4) | Kết quả đo thực tế |
| :--- | :--- |
| Bộ test đơn vị `pytest` trên Pi 4 | **`117 / 118` đạt** *(1 test biểu đồ thiếu `matplotlib` không dùng trên xe)* |
| Cổng `udev` cố định | `/dev/robot2wd_pico`, `/dev/robot2wd_huskylens` nhận đúng tự động |
| Camera AI `HuskyLens` (`tag_recognition`) | Phát `/huskylens/detections` ổn định **`10 Hz`** qua USB `3 Mbps` |
| Cảm biến `MPU6050` (`/imu/data`) | Hoạt động qua patch clone (`acc ≈ (0.46, 0.30, 9.84) m/s²`, `gyro ≈ 0`) |
| Bám tốc độ PID (`/cmd_vel = +0,080 m/s`, `2,5 s`) | **`avg_vx = +0,0771 m/s` (`96,4%`)**, lệch ngang `-0,9 mm`, phanh về `0,0000 m/s` |
| Nhiệt độ & nguồn tải toàn phần | CPU Pi 4 **`37,0°C`**, **`0`** cảnh báo sụt áp / quá dòng USB |

### 2. Đánh giá trong mô phỏng (Gazebo Harmonic)

| Thí nghiệm (đồng bộ thông số robot thật) | Kết quả |
| :--- | :--- |
| **Nav2** — 20 đích ngẫu nhiên | **`20 / 20` thành công** · sai số vị trí thật `0,069 ± 0,035 m` |
| **UMBmark** — hình vuông cạnh `1,5 m` (`odom_ang_bias = 0,01`) | `0,137 m` (CW) và `0,110 m` (CCW), sai số hướng đổi dấu (đúng dấu hiệu sai số hệ thống) |
| **EKF** — sai số hướng cuối (encoder lệch `0,02`, gyro bias `0,003`) | Không IMU: `0,629 rad` · Encoder + IMU: `0,367 ± 0,147 rad` · Chỉ góc từ IMU: `0,238 rad` |

> Chi tiết phương pháp đo và phân tích nằm tại [`docs/results/README.md`](docs/results/README.md) và [`docs/results/report.md`](docs/results/report.md).

---

## 📂 Cấu trúc kho mã nguồn

```text
robot2wd-sim/
├── src/
│   ├── robot2wd_description/   # Thông số vật lý (robot_params.yaml) & URDF xacro
│   ├── robot2wd_bringup/       # Launch (sim / slam / nav / real), EKF, slam_toolbox, Nav2, map
│   ├── robot2wd_apps/          # Tuần tra waypoint + xác nhận tag, script đánh giá UMBmark/Nav/EKF
│   └── robot2wd_vision/        # Driver HuskyLens thật (huskylens_node) & mô phỏng (huskylens_sim)
├── firmware/                   # Cấu hình linorobot2_hardware (robot2wd_pico_config.h) cho Pico
├── hardware/                   # Trọn bộ phần cứng: CAD DXF, 7 sơ đồ, BOM 4,97 triệu, patch IMU, tool test
├── scripts/                    # Cài môi trường sim/robot, udev rules, autostart systemd, chạy eval
└── docs/                       # Hướng dẫn bringup, HuskyLens, báo cáo kết quả & quyết định thiết kế
```

---

## 🚀 Bắt đầu nhanh

### Nhánh A — Chạy mô phỏng (Ubuntu 24.04 trên Laptop / PC)

**1. Cài môi trường và build workspace:**

```bash
sudo bash scripts/setup_sim_env.sh
source scripts/env.sh                # nạp ROS 2 Jazzy, đặt ROS_DOMAIN_ID=0
colcon build --symlink-install
source install/setup.bash
```

<details>
<summary>⚙️ Lưu ý tùy chọn về mirror ROS và môi trường sandbox</summary>

- `setup_sim_env.sh` mặc định dùng mirror OSUOSL (`ROS_APT_BASE`); trên mạng thường có thể đặt `ROS_APT_BASE=http://packages.ros.org/ros2/ubuntu`.
- Chỉ trong sandbox cloud có `/usr/bin/python3` trỏ tới 3.13 mới cần chạy thêm `sudo bash scripts/sandbox_use_python312.sh` (Ubuntu 24.04 chuẩn mặc định đã là Python 3.12).

</details>

**2. Chạy Gazebo + SLAM hoặc Nav2 + Tuần tra:**

```bash
# Terminal 1: Khởi động Gazebo + bridge (thêm headless:=false nếu muốn mở cửa sổ 3D)
ros2 launch robot2wd_bringup sim.launch.py

# Terminal 2a: Tạo bản đồ mới (EKF + slam_toolbox) và lái bằng bàn phím
ros2 launch robot2wd_bringup slam.launch.py use_sim_time:=true
ros2 run teleop_twist_keyboard teleop_twist_keyboard
# Hoặc chạy tự động một vòng và lưu map vào src/robot2wd_bringup/maps/room.*:
bash scripts/make_room_map.sh

# Terminal 2b: Điều hướng Nav2 trên map có sẵn
ros2 launch robot2wd_bringup nav.launch.py use_sim_time:=true set_initial_pose:=true \
  map:=$(ros2 pkg prefix robot2wd_bringup)/share/robot2wd_bringup/maps/room.yaml

# Terminal 3: Tuần tra theo danh sách waypoint
ros2 run robot2wd_apps patrol --ros-args \
  -p waypoints:=src/robot2wd_apps/config/waypoints.yaml -p loops:=2 -p use_sim_time:=true
```

- **Xác nhận trạm bằng HuskyLens:** thêm `huskylens:=true` vào `sim.launch.py` và khai báo `tag: <ID>` trong file waypoint — robot tới trạm sẽ đợi thấy đúng tag và căn giữa ảnh trước khi tính hoàn thành (xem [`docs/huskylens.md`](docs/huskylens.md)).
- `patrol` in mỗi điểm một dòng `PATROL_RESULT name=... loop=... ok=True|False`, tự bỏ qua điểm quá hạn (`-p goal_timeout:=150`) và đi tiếp.

---

### Nhánh B — Triển khai trên robot thật (Raspberry Pi 4 + Pico)

> Xem hướng dẫn đầy đủ từng bước kiểm tra tại **[`docs/bringup.md`](docs/bringup.md)**.

**1. Cài ROS 2 Jazzy, `micro_ros_agent`, `sllidar_ros2` và luật `udev` trên Pi 4:**

```bash
bash scripts/setup_robot.sh
```

**2. Nạp firmware Pico:**
- Dùng cấu hình [`firmware/robot2wd_pico_config.h`](firmware/robot2wd_pico_config.h) với `linorobot2_hardware` (nhánh `jazzy`).
- Nếu dùng mạch `GY-521 / MPU6050` bản clone, áp thêm [`hardware/patches/default_imu_mpu6050_clone.patch`](hardware/patches/default_imu_mpu6050_clone.patch) (chi tiết trong [`firmware/README.md`](firmware/README.md)).

**3. Khởi chạy SLAM hoặc Nav2 trên xe thật:**

```bash
# Chế độ lập bản đồ (SLAM)
ros2 launch robot2wd_bringup real.launch.py mode:=slam \
  serial_port:=/dev/robot2wd_pico lidar_port:=/dev/robot2wd_lidar

# Chế độ tự hành (Nav2) — đặt vị trí ban đầu bằng "2D Pose Estimate" trong RViz
ros2 launch robot2wd_bringup real.launch.py mode:=nav map:=$HOME/maps/phong.yaml \
  serial_port:=/dev/robot2wd_pico lidar_port:=/dev/robot2wd_lidar

# (Tùy chọn) Tự chạy khi bật nguồn Pi qua systemd (/etc/default/robot2wd):
bash scripts/install_autostart.sh --now
```

---

## 📏 Thông số robot chuẩn

Nguồn duy nhất cho URDF và script khám phá nằm ở [`src/robot2wd_description/config/robot_params.yaml`](src/robot2wd_description/config/robot_params.yaml) (gốc `base_link` ở tâm trục 2 bánh chính). Khi sửa thông số, cần cập nhật khớp `nav2_params.yaml` — `test_params_consistency.py` sẽ tự động kiểm tra chéo.

| Thông số | Giá trị | Ghi chú / Nguồn |
| :--- | :--- | :--- |
| Khung cơ khí | `0,25 × 0,20 m`, cao `0,09 m` | Mica 2 tầng (`5 mm` + `3 mm`); thân từ `x = −0,075 m` (đuôi) đến `+0,175 m` (mũi) |
| Đường kính bánh / Track | `0,065 m` / `0,23 m` | Bánh `65 mm`, track tâm–tâm `0,23 m` (`0,26 m` mép–mép) |
| Động cơ & Encoder | `GA25-370 12V 130 RPM` · `1980` xung/vòng | Đấu thẳng `3,3V` từ Pico Pin 36 (không cấp `5V`, không dùng `TXS0108E`) |
| Driver L298N | `USE_GENERIC_2_IN_MOTOR_DRIVER` | **Bắt buộc tháo 2 jumper `ENA/ENB`** (3 chân GPIO/motor) |
| Giới hạn vận tốc Nav2 | `0,25 m/s` · `1,0 rad/s` | Chừa dư sụt áp L298N (firmware giới hạn `85% = 0,376 m/s`) |
| Vị trí & hướng `MPU6050` | `imu_yaw = −1,5708 rad` | Mặt ngửa, mũi tên `+Y` hướng đầu xe (`I2C0 0x68`) |
| Vị trí `HuskyLens` | `x ≈ +0,17 m`, cao `0,085 m` | Gắn mũi tầng 1, thấp hơn mặt quét LiDAR |
| Vị trí `RPLIDAR A1M8` | `lidar_x = +0,125 m`, cao `~0,15 m` | Theo DXF; vùng mù `< 0,15 m` (~10 cm trước mũi xe) |

> **2 mục cần chốt sau khi lắp thân RPLIDAR A1M8:** kiểm tra góc `lidar_yaw` (`0` hay `3.14159` trên RViz) và chạy `calibration` chốt `COUNTS_PER_REV1/2` cho từng bánh.

---

## 🧪 Kiểm thử & Đánh giá tự động

```bash
source scripts/env.sh && source install/setup.bash

# Test nhanh (không cần Gazebo)
python3 -m pytest src/robot2wd_apps/test src/robot2wd_description/test -q

# Toàn bộ bộ test (bao gồm tích hợp SLAM & Nav2 trong Gazebo, ~11 phút)
python3 -m pytest

# Chạy từng thí nghiệm đánh giá (ghi CSV vào results/)
bash scripts/run_eval.sh umbmark --side 1.5 --runs 3
bash scripts/run_eval.sh nav --n 20 --seed 1
bash scripts/run_eval.sh ekf

# Chạy trọn bộ batch (~1 giờ) và sinh báo cáo tự động
bash scripts/run_eval_batch.sh
```

---

## 🛠️ Xử lý sự cố & Lựa chọn kỹ thuật

<details>
<summary>🔧 Xử lý sự cố thường gặp (Nav2, AMCL, ROS_DOMAIN_ID, pytest)</summary>

- **Nav2 không lên, AMCL không active:** lỗi mất phản hồi dịch vụ lifecycle khi CPU bận (`map_server: failed to send response`). Dừng `nav.launch.py` và chạy lại (bộ test tự động thử lại tối đa 3 lần).
- **AMCL báo `cannot publish a pose or update the transform`:** chưa đặt pose ban đầu. Dùng nút `2D Pose Estimate` trên RViz hoặc publish `/initialpose` (Nav2 chờ tối đa 300 s).
- **Script `eval_*` / `make_room_map.sh` báo lỗi ngay:** kiểm tra sim/EKF/Nav2 đã chạy chưa và có cùng `ROS_DOMAIN_ID=0` không.
- **Phiên `pytest` dừng với mã thoát 2:** còn tiến trình Gazebo/ROS cũ đang chạy nền — dừng các tiến trình được in ra rồi chạy lại.
- **MPU6050 báo `IMU init failed` trên Pico:** áp patch [`hardware/patches/default_imu_mpu6050_clone.patch`](hardware/patches/default_imu_mpu6050_clone.patch).

</details>

<details>
<summary>🧠 Lựa chọn kỹ thuật đã ghi nhận</summary>

- **Controller Nav2:** `RegulatedPurePursuit` (nhẹ hơn MPPI, hợp Pi 4 và robot tốc độ thấp); `planner tolerance = 0,1 m` để đích nằm trong vật cản báo thất bại thay vì trượt sang ô kề.
- **Footprint costmap:** đa giác `0,25 × 0,26 m` lệch trước `5 cm` so với trục bánh thay vì hình tròn `robot_radius`.
- **Cân bằng trọng tâm:** pin LiPo và Pi 4 đặt lệch về phía bánh mắt trâu (`~5 cm` trước trục bánh) để tránh ngửa xe khi phanh gấp làm nghiêng LiDAR.
- **Tối ưu mô phỏng:** LiDAR mô phỏng `360` tia/vòng (A1M8 thật ~1450) để chạy nhẹ trên CPU không GPU; có thể chỉnh `lidar_samples` khi cần.
- Chi tiết lý do và các hạng mục đánh đổi nằm tại [`docs/superpowers/decisions.md`](docs/superpowers/decisions.md).

</details>
