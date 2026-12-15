# Robot 2WD (linorobot2) — Thiết kế giai đoạn mô phỏng

Ngày: 2026-12-15 · Trạng thái: đã duyệt bằng lời (hướng A + C, cách 1, wheelbase 26 cm mép–mép)

## Ý định và lý do
Đồ án robot tự hành 2WD dùng Pi 4 8GB + Pico (micro-ROS) + RPLIDAR A1M8 + MPU6050.
Linh kiện còn đang giao, thân A1M8 chưa mua. Mục tiêu giai đoạn này: có bộ code ROS 2
chạy được trong mô phỏng với đúng thông số robot, để khi phần cứng về chỉ cần đổi
launch từ `sim` sang `real`, không viết lại.

## Mục tiêu
- Mô phỏng robot đúng thông số BOM, chạy được SLAM, AMCL, Nav2 trong phòng mô phỏng.
- Node tuần tra theo waypoint có tên (hướng A).
- Bộ script đánh giá có số liệu (hướng C): UMBmark odometry, tỉ lệ thành công Nav2, sai số AMCL, so sánh có/không IMU trong EKF.
- README chạy giống nhau trên laptop và Pi.

## Không phải mục tiêu
- Firmware Pico thật (micro-ROS), cấu hình L298N chân GPIO: làm khi có phần cứng.
- Camera, nhận diện vật thể, bám người (mở rộng sau).

## Phản mục tiêu
Mô phỏng chạy đẹp nhưng dùng thông số không giống robot thật (ví dụ tốc độ 0,5 m/s)
nên không chuyển sang robot được.

## Ràng buộc
- ROS 2 Jazzy, Ubuntu 24.04, Gazebo Harmonic, linorobot2 nhánh jazzy.
- Sandbox không GPU: LiDAR render phần mềm, có thể chậm.
- Đồ án chạy trên Pi 4: CPU hạn chế, tốc độ robot thấp.

## Thông số robot đưa vào mô phỏng (nguồn: BOM + người dùng)
| Thông số | Giá trị | Nguồn |
|---|---|---|
| Đường kính bánh | 0,065 m | người dùng xác nhận 6,5 cm (khớp BOM dòng 29) |
| Khoảng cách mép ngoài 2 bánh | 0,26 m | người dùng đo |
| Track (tâm–tâm) | **0,23 m** | 0,26 (mép–mép, người dùng đo) − bề rộng bánh 0,03 (người dùng đo) |
| Tốc độ động cơ | 50 rpm → 0,17 m/s lý thuyết; dùng max 0,14 m/s | BOM dòng 27, trừ sụt áp L298N |
| Khung | mica 0,20 × 0,25 m, 2 tầng, cách nhau 50 mm | BOM dòng 31–32 |
| Độ cao LiDAR | khoảng 0,12 m trên mặt đất | GIẢ ĐỊNH |
| LiDAR A1M8 | 360°, 12 m, 5,5 Hz, 8000 mẫu/s | datasheet A1M8 |
| IMU | MPU6050, nhiễu gyro/accel mức module rẻ | BOM dòng 8 |

## Các cách đã cân nhắc
1. **ROS 2 + Gazebo + linorobot2 headless (đã chọn).** Dùng lại được 100% trên robot thật; rủi ro là cài nặng và LiDAR render phần mềm chậm.
2. Bộ mô phỏng Python thuần: chắc chạy nhưng phải viết lại SLAM/planner, không chuyển sang robot thật.
3. Chỉ viết code không chạy: không kiểm chứng được.
Lý do chọn 1: giữ được tính chuyển giao sang phần cứng. Nếu Gazebo không chạy nổi
trong sandbox thì quay về cách 2 chỉ cho phần đánh giá odometry.

## Kiến trúc
Workspace `robot2wd_ws/src/` gồm 3 package:
- `robot2wd_description`: URDF/SDF theo bảng trên (plugin diff-drive, lidar, imu).
- `robot2wd_bringup`: launch `sim.launch.py` và `real.launch.py`, config EKF, slam_toolbox, AMCL, Nav2 (đã chỉnh tốc độ thấp), map phòng mô phỏng.
- `robot2wd_apps`: node `patrol` (waypoint có tên), script `eval_*` cho phần C.

## Việc để builder tự quyết
Chọn thư viện controller của Nav2 (DWB hoặc MPPI), kích thước phòng mô phỏng,
số lần lặp mỗi thí nghiệm. Ghi lại lựa chọn trong README.

## Rủi ro đã biết
- Chưa chắc Gazebo headless với LiDAR chạy được trong sandbox → bước đầu tiên là spike kiểm tra.
- Track và độ cao LiDAR là giả định, phải đo lại trên robot thật.
- Checklist L298N trong BOM có điểm mâu thuẫn (EN jumper vs chế độ 2-IN), xử lý khi làm firmware.
