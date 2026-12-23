# Robot 2WD tự hành (Pi 4 + Pico + RPLIDAR A1M8) — mô phỏng và code

Workspace ROS 2 Jazzy cho robot 2 bánh vi sai: SLAM, AMCL, Nav2, tuần tra waypoint và các script đánh giá.
Mô phỏng chạy bằng Gazebo Harmonic (headless được, không cần GPU). Cùng các launch/config đó chuyển sang robot thật
bằng `real.launch.py`.

```
src/
  robot2wd_description/   thông số robot (robot_params.yaml) + URDF xacro
  robot2wd_bringup/       world, bridge, launch (sim / slam / nav / real), config EKF, slam_toolbox, Nav2, map
  robot2wd_apps/          patrol (waypoint, xác nhận trạm bằng tag), metrics, eval_umbmark / eval_nav / eval_ekf_compare
  robot2wd_vision/        HuskyLens: đọc qua USB trên Pi (huskylens_node) và bản mô phỏng (huskylens_sim)
scripts/                  cài môi trường, tạo map, chạy thí nghiệm
firmware/                 cấu hình linorobot2_hardware cho Raspberry Pi Pico
hardware/                 hồ sơ phần cứng trọn gói: CAD cắt laser DXF, sơ đồ đấu dây, BOM 4,97 triệu, patch MPU6050, tool test
docs/superpowers/         thiết kế (specs/) và kế hoạch thực hiện (plans/)
```

## 1. Cài môi trường

Ubuntu 24.04 (laptop hoặc Pi 4). Trên máy chuẩn:

```bash
sudo bash scripts/setup_sim_env.sh
```

Script mặc định dùng mirror OSUOSL cho kho ROS (`ROS_APT_BASE`), vì `packages.ros.org` trả sai chứng chỉ TLS trong sandbox.
Trên máy thường có thể đặt `ROS_APT_BASE=http://packages.ros.org/ros2/ubuntu`.

**Chỉ trong sandbox cloud** `/usr/bin/python3` trỏ về 3.13 nên cần chạy thêm
`sudo bash scripts/sandbox_use_python312.sh`. Trên Ubuntu 24.04 chuẩn mặc định đã là 3.12.

## 2. Build và chạy mô phỏng

```bash
source scripts/env.sh          # nạp ROS, đặt ROS_DOMAIN_ID=0 (khớp firmware Pico)
colcon build --symlink-install
source install/setup.bash

# Terminal 1: Gazebo + cầu nối (thêm headless:=false nếu có màn hình)
ros2 launch robot2wd_bringup sim.launch.py

# Terminal 2a: xây map mới (EKF + slam_toolbox), lái bằng teleop rồi lưu map
ros2 launch robot2wd_bringup slam.launch.py use_sim_time:=true
ros2 run teleop_twist_keyboard teleop_twist_keyboard

# hoặc tự động: chạy một vòng và lưu src/robot2wd_bringup/maps/room.*
bash scripts/make_room_map.sh

# Terminal 2b: điều hướng trên map có sẵn. Trong sim robot bắt đầu ở gốc map nên thêm set_initial_pose:=true;
# trên robot thật bỏ tham số này và đặt pose bằng "2D Pose Estimate" trong RViz (Nav2 chờ tối đa 300 s)
ros2 launch robot2wd_bringup nav.launch.py use_sim_time:=true set_initial_pose:=true map:=$(ros2 pkg prefix robot2wd_bringup)/share/robot2wd_bringup/maps/room.yaml

# Terminal 3: tuần tra các waypoint có tên (file mẫu: src/robot2wd_apps/config/waypoints.yaml)
ros2 run robot2wd_apps patrol --ros-args -p waypoints:=src/robot2wd_apps/config/waypoints.yaml -p loops:=2 -p use_sim_time:=true
```

**Xác nhận trạm bằng HuskyLens:** thêm `huskylens:=true` khi chạy `sim.launch.py` và khai báo `tag: <ID>` cho waypoint;
robot tới trạm sẽ đợi thấy đúng tag, căn tag vào giữa ảnh, rồi mới tính là thành công. Xem `docs/huskylens.md`.

`patrol` in mỗi điểm một dòng `PATROL_RESULT name=... loop=... ok=True|False`, bỏ qua điểm thất bại hoặc quá hạn
(`-p goal_timeout:=150`) và đi tiếp. Mã thoát 2 chỉ khi file waypoint sai.

## 3. Đánh giá (hướng C)

Mỗi thí nghiệm có script bọc sẵn: dựng sim, chạy, dọn dẹp tiến trình, ghi CSV vào `results/`.

```bash
bash scripts/run_eval.sh umbmark --side 1.5 --runs 3     # sai số hình vuông hở, cả hai chiều
bash scripts/run_eval.sh nav --n 20 --seed 1             # tỉ lệ thành công Nav2 + sai số vị trí thật
bash scripts/run_eval.sh ekf                             # EKF có IMU và không IMU, cùng một lần chạy
```

Vị trí thật lấy từ Gazebo (`/ground_truth/pose`), chỉ có trong mô phỏng. Nhiễu odometry của sim
(`odom_noise`: 2% vận tốc dài, 3% vận tốc góc, thêm `odom_ang_bias` rad/s) được thêm vào vì odom gốc của Gazebo hoàn hảo.

Chạy cả loạt (UMBmark 5 lần mỗi chiều, EKF 10 lần với 10 chuỗi nhiễu, Nav2 20 đích; khoảng 1 giờ) và sinh báo cáo:

```bash
bash scripts/run_eval_batch.sh
```

Kết quả mới nhất: `docs/results/report.md` (bảng, biểu đồ) và phân tích ở `docs/results/README.md`. Tóm tắt:

| Thí nghiệm | Kết quả |
|---|---|
| Nav2, 20 đích ngẫu nhiên | 20/20 thành công; sai số vị trí thật 0,069 ± 0,035 m |
| UMBmark, cạnh 1,5 m (`odom_ang_bias` 0,01) | 0,137 m và 0,110 m theo hai chiều, sai số hướng đổi dấu: dấu hiệu sai số hệ thống |
| EKF, sai số hướng cuối (encoder lệch 0,02 rad/s, gyro bias 0,003 rad/s) | không IMU 0,629; encoder + IMU 0,367 ± 0,147 (tuỳ dấu bias); vận tốc góc chỉ từ IMU 0,238 rad |

Kết luận về EKF phụ thuộc tỉ lệ giữa bias encoder và bias con quay (cả hai đều là giả định); xem `docs/results/README.md` và cách
đo trên robot thật để chọn cấu hình.

## 4. Chạy trên robot thật

Làm theo **`docs/bringup.md`** (từng bước, có cách kiểm tra). Tóm tắt:

```bash
bash scripts/setup_robot.sh
```

Script này chạy trên Pi 4: cài ROS 2 Jazzy không kèm Gazebo, build `micro_ros_agent` và `sllidar_ros2` từ mã nguồn
(Jazzy chưa có gói apt cho hai gói này) vào `src/third_party/`, cài luật udev cho `/dev/robot2wd_pico`, `/dev/robot2wd_lidar`
và `/dev/robot2wd_huskylens`.
Firmware Pico: `firmware/README.md` (cấu hình `firmware/robot2wd_pico_config.h` cho linorobot2_hardware, sơ đồ chân, hiệu chỉnh).
Hồ sơ phần cứng, bản vẽ CAD DXF, sơ đồ đấu dây, BOM thực tế và kết quả test thật ngày 23/12/2026: **`hardware/README.md`** và **`hardware/BOM_CHI_PHI.md`**.

```bash
ros2 launch robot2wd_bringup real.launch.py mode:=slam serial_port:=/dev/robot2wd_pico lidar_port:=/dev/robot2wd_lidar
```

```bash
ros2 launch robot2wd_bringup real.launch.py mode:=nav map:=$HOME/maps/phong.yaml serial_port:=/dev/robot2wd_pico lidar_port:=/dev/robot2wd_lidar
```

Tự chạy khi bật Pi (dịch vụ systemd, cấu hình ở `/etc/default/robot2wd`): `bash scripts/install_autostart.sh --now`; xem `docs/bringup.md` mục 9.

Đã đối chiếu với mã nguồn linorobot2_hardware và sllidar_ros2: firmware phát `/odom/unfiltered` và `/imu/data`
(MPU6050 không có từ kế nên không cần bộ lọc Madgwick), nhận `/cmd_vel`, serial 921600 baud; sllidar chạy chế độ quét điển hình
của A1M8 như launch A1 chính thức. Launch thật không chứa node mô phỏng nào.

## 5. Thông số robot và giả định cần đo lại

Nguồn: bảng phần cứng chuẩn 22/12/2026 (bản vẽ cắt laser DXF và mạch thật). Gốc toạ độ `base_link` ở giữa trục hai bánh.

Các giá trị nằm trong `src/robot2wd_description/config/robot_params.yaml`. File này sinh URDF và là nguồn tốc độ cho script khám phá map.
Cấu hình Nav2 (`nav2_params.yaml`: tốc độ, footprint) **ghi tay lại** các giá trị đó; sau khi sửa `robot_params.yaml` phải sửa theo,
và `test_params_consistency.py` sẽ báo lỗi nếu hai bên lệch nhau.

| Thông số | Giá trị | Nguồn |
|---|---|---|
| Đường kính bánh | 0,065 m | người dùng xác nhận |
| Track (tâm–tâm) | 0,23 m | **cần đo chốt**; 0,26 m mép–mép trừ bề rộng bánh 0,03 m, cả hai do người dùng đo |
| Động cơ | GA25-370 12 V, 130 rpm | firmware giới hạn 85% = 110,5 rpm = 0,376 m/s |
| Tốc độ tối đa | 0,25 m/s, 1,0 rad/s | tự chọn, còn dư cho sụt áp L298N; bánh ngoài cần 107 rpm khi vừa chạy vừa quay hết mức |
| Khung | 0,25 × 0,20 m, cao 0,09 m | mica 2 tầng; thân từ x = −0,075 (đuôi) đến +0,175 m (mũi) |
| Độ cao LiDAR | 0,15 m | xấp xỉ, đo lại khi lắp |
| Vị trí HuskyLens | trước trục bánh 0,17 m, cao 0,085 m | xấp xỉ, đo lại tâm ống kính |
| Hướng MPU6050 (`imu_yaw`) | −1,5708 rad | mặt ngửa, mũi tên +Y hướng đầu xe |
| Vị trí LiDAR (`lidar_x`) | 0,125 m trước trục bánh | bản vẽ DXF |
| Góc lắp LiDAR (`lidar_yaw`) | 0 rad | **giả định**; nếu vật trước robot hiện ra phía sau trên RViz thì đặt `lidar_yaw: 3.14159` |
| Số xung encoder/vòng bánh | 1980 | đo trên xe; chốt lại từng bánh bằng công cụ calibration |
| Trọng tâm lệch trước trục bánh | 0,05 m | **giả định**; bản đầu để trọng tâm ngay trục bánh thì sim bị ngửa ra sau khi phanh |
| Nhiễu IMU | 0,005 rad/s, 0,05 m/s² | **giả định** (MPU6050 giá rẻ) |

LiDAR A1M8 không đo được vật gần hơn 0,15 m, nên có một vùng mù khoảng 10 cm ngay trước mũi xe.

Trên robot thật cũng cần cân bằng như vậy: đặt pin và Pi lệch về phía bánh mắt trâu, nếu không robot sẽ ngửa khi phanh
và LiDAR bị nghiêng.

## 6. Điểm cần kiểm tra khi làm firmware

- **L298N** dùng `USE_GENERIC_2_IN_MOTOR_DRIVER`: theo mã nguồn linorobot2_hardware, chế độ này nối 2 chân hướng vào IN1/IN2
  và chân PWM vào ENA/ENB, nên **phải tháo jumper ENA/ENB**, mỗi motor 3 chân GPIO. Checklist trong BOM là đúng.
- Encoder cấp 3,3 V từ chân 36 của Pico và nối thẳng, không dùng TXS0108E. Không cấp 5 V cho encoder khi nối thẳng.
- Chi tiết và sơ đồ chân: `firmware/README.md`.

## 7. Chạy test

```bash
source scripts/env.sh && source install/setup.bash
python3 -m pytest      # ~11 phút (có test SLAM và Nav2 chạy trong Gazebo); pytest.ini chỉ chọn test của robot2wd
python3 -m pytest src/robot2wd_apps/test src/robot2wd_description/test -q   # nhanh, không cần sim
```

Các test tích hợp tự dựng sim. Nếu còn tiến trình Gazebo/ROS cũ đang chạy, phiên test dừng ngay (mã 2) và liệt kê chúng.

## 8. Xử lý sự cố

- **Nav2 không lên, AMCL không bao giờ active**: trong log có dòng `map_server: failed to send response to /map_server/change_state (timeout)`
  và `lifecycle_manager_localization` không bao giờ báo "Managed nodes are active". Đây là phản hồi dịch vụ lifecycle bị mất lúc khởi động
  (thấy khi CPU bận, lỗi khám phá DDS/Nav2). Dừng `nav.launch.py` và chạy lại; test tự động thử lại tối đa 3 lần.
- **Nav2 chờ mãi, log lặp "AMCL cannot publish a pose or update the transform"**: chưa đặt pose ban đầu. Đặt bằng RViz hoặc
  `ros2 topic pub --once /initialpose geometry_msgs/msg/PoseWithCovarianceStamped ...`; Nav2 chờ tối đa 300 s.
- **Script `eval_*` / `make_room_map.sh` kết thúc ngay với "LỖI"**: sim, EKF hoặc Nav2 chưa chạy (hoặc khác `ROS_DOMAIN_ID`). Chúng hết thời gian chờ theo đồng hồ thật.
- **Phiên test dừng ngay (mã 2)**: còn tiến trình ROS/Gazebo cũ, dừng chúng theo danh sách được in ra.

## 9. Lựa chọn kỹ thuật đã ghi lại

- Controller Nav2: RegulatedPurePursuit (nhẹ hơn MPPI, hợp Pi 4 và robot chậm); `planner tolerance` 0,1 m nên đích trong vật cản thất bại thay vì trượt sang ô kề.
- Costmap dùng footprint đa giác 0,25 × 0,26 m (lệch về trước 5 cm so với trục bánh) thay vì `robot_radius`.
- Sim dùng LiDAR 360 tia/vòng (A1M8 thật khoảng 1450) cho nhẹ; sửa `lidar_samples` nếu muốn sát thực tế.
- Quyết định chi tiết, lý do, việc chưa làm và những gì cần kiểm chứng trên phần cứng nằm trong `docs/superpowers/decisions.md`.
