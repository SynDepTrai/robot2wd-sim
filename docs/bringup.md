# Bring-up robot thật từng bước

Làm theo thứ tự. Mỗi bước có cách kiểm tra; chỉ sang bước sau khi bước trước đạt. Lệnh ROS chạy trên Pi sau khi
`source /opt/ros/jazzy/setup.bash && source ~/robot2wd-sim/install/setup.bash`. RViz chạy trên laptop cùng mạng
(cùng `ROS_DOMAIN_ID`).

## 0. Điện (chưa cắm Pi, chưa cắm Pico)

Theo checklist trong BOM:
1. Cầu chì 10 A nối tiếp sau cực (+) pin 3S, rồi công tắc tổng, rồi domino chia 12 V cho XY-3606 và L298N.
2. Đo áp ra XY-3606 bằng đồng hồ vạn năng: phải khoảng 5,0–5,2 V. Kiểm tra đúng cực +/− của dây Type-C 18AWG.
3. Kiểm tra thứ tự 6 dây encoder GA25-370 **trước khi cấp 12 V** (nhầm 12 V vào chân Hall là cháy encoder).
4. Tháo 2 jumper ENA/ENB trên L298N. Nối chung GND của mọi mạch.
5. Đặt ngưỡng hú của BX100 ở 3,5–3,6 V/cell.

## 1. Phần mềm trên Pi

Ubuntu 24.04 Server 64-bit trên thẻ nhớ, rồi:

```bash
git clone https://github.com/tuantruong1607/robot2wd-sim.git ~/robot2wd-sim
```

```bash
cd ~/robot2wd-sim && bash scripts/setup_robot.sh
```

Script cài ROS 2 Jazzy (không có Gazebo), build `micro_ros_agent` và `sllidar_ros2` từ mã nguồn và cài luật udev.
Kết thúc phải in `ROBOT_SETUP_OK`. Sau đó rút cắm lại thiết bị USB: phải thấy `/dev/robot2wd_pico`, `/dev/robot2wd_lidar`
và `/dev/robot2wd_huskylens`. HuskyLens và LiDAR cùng mã USB nên phải kiểm tra mỗi tên trỏ đúng thiết bị: rút một cái ra xem tên nào mất.
Pico đang chạy MicroPython cũng hiện `/dev/robot2wd_pico`; chỉ dùng được với ROS sau khi nạp firmware ở bước 2.

## 2. Firmware Pico

Làm theo `firmware/README.md`: nạp firmware, chạy `test_motors` (chiều quay, dấu encoder), `calibration`
(số xung/vòng), `test_sensors` (IMU).

## 3. Pico ↔ ROS

```bash
ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/robot2wd_pico --baudrate 921600
```

Kiểm tra (terminal khác):

```bash
ros2 topic list
```

Phải có `/odom/unfiltered`, `/imu/data`, `/cmd_vel`.

```bash
ros2 topic hz /odom/unfiltered
```

Kê robot lên (bánh không chạm đất), cho bánh quay tiến chậm 3 giây:

```bash
ros2 topic pub -r 10 -t 30 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.05}}"
```

Đạt khi: cả hai bánh quay tiến, `twist.linear.x` trong `/odom/unfiltered` khoảng 0,05, và bánh dừng trong 0,2 s sau khi
ngừng gửi lệnh.

## 4. Odometry trên sàn

Đặt robot trên sàn, đánh dấu vị trí, chạy thẳng 1 m bằng teleop:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

So `pose.pose.position.x` trong `/odom/unfiltered` với thước đo. Lệch trên 5% thì kiểm tra lại `COUNTS_PER_REV` và
`WHEEL_DIAMETER`. Quay tại chỗ 360°: sai lệch góc lớn thì kiểm tra `LR_WHEELS_DISTANCE` (track = 0,23 m).
IMU: quay robot ngược chiều kim đồng hồ thì `angular_velocity.z` trong `/imu/data` phải dương.

## 5. LiDAR

```bash
ros2 launch robot2wd_bringup real.launch.py mode:=slam serial_port:=/dev/robot2wd_pico lidar_port:=/dev/robot2wd_lidar
```

Trên laptop mở RViz:

```bash
ros2 launch robot2wd_bringup rviz.launch.py
```

Đặt một hộp ngay **trước** robot. Nếu trên RViz hộp hiện phía sau robot, đổi `lidar_yaw: 3.14159` trong
`src/robot2wd_description/config/robot_params.yaml`, build lại. Đo độ cao thật của mặt quét để sửa `lidar_height`.

## 6. Xây bản đồ (SLAM)

Vẫn với `mode:=slam`, lái chậm quanh phòng bằng teleop, rồi lưu map:

```bash
ros2 run nav2_map_server map_saver_cli -f ~/maps/phong
```

## 7. Điều hướng

```bash
ros2 launch robot2wd_bringup real.launch.py mode:=nav map:=$HOME/maps/phong.yaml serial_port:=/dev/robot2wd_pico lidar_port:=/dev/robot2wd_lidar
```

Trên RViz: bấm "2D Pose Estimate" và kéo đúng vị trí, hướng của robot (Nav2 chờ tối đa 300 s). Sau đó thử một
"Nav2 Goal" gần, cách robot 1 m, rồi mới đến tuần tra:

```bash
ros2 run robot2wd_apps patrol --ros-args -p waypoints:=<file_waypoint.yaml> -p loops:=1
```

Toạ độ waypoint phải lấy theo bản đồ mới của phòng thật (đọc trên RViz), không dùng file mẫu của phòng mô phỏng.

## 8. HuskyLens (tuỳ chọn)

Cắm USB, cài đặt và học tag theo `docs/huskylens.md`, rồi thêm `huskylens:=true` vào `real.launch.py`. Kiểm tra:

```bash
ros2 topic echo /huskylens/detections
```

Khai báo `tag: <ID>` cho các waypoint có dán tag; `patrol` sẽ xác nhận từng trạm.

## 9. Tự khởi động khi bật Pi (cho buổi demo)

Sau khi các bước trên chạy ổn bằng tay:

```bash
bash scripts/install_autostart.sh --now
```

Lệnh này cài dịch vụ systemd `robot2wd`, tạo file cấu hình `/etc/default/robot2wd` (chạy lại lệnh cài không ghi đè file này),
và chạy ngay. Từ lần bật Pi sau, robot tự chạy `real.launch.py`; micro-ROS agent tự chờ Pico, LiDAR tự khởi động lại nếu cắm muộn.

Đổi chế độ: sửa `/etc/default/robot2wd` rồi `sudo systemctl restart robot2wd`. Ví dụ điều hướng trên bản đồ đã lưu:

```
MODE=nav
MAP=/home/<user>/maps/phong.yaml
HUSKYLENS=true
```

Xem log, dừng, gỡ:

```bash
journalctl -u robot2wd -f
```

```bash
sudo systemctl stop robot2wd
```

```bash
bash scripts/install_autostart.sh --uninstall
```

Lưu ý:
- **Để robot đứng yên khi bật nguồn:** firmware hiệu chỉnh con quay MPU6050 ngay lúc Pico khởi động.
- **Chế độ `nav`:** AMCL không tự đoán vị trí, nên mỗi lần bật vẫn phải đặt "2D Pose Estimate" trên RViz (Nav2 chờ tối đa 300 s).
- `ROS_DOMAIN_ID` trong file cấu hình phải giống laptop chạy RViz.
- Cấu hình sai (ví dụ `MODE=nav` mà `MAP` không tồn tại) thì dịch vụ dừng ngay, lý do ghi trong `journalctl`.

## Khi có sự cố

Xem mục "Xử lý sự cố" trong `README.md`. Pico mất kết nối thì đèn LED nháy; rút cắm lại USB và chạy lại micro-ROS agent.
