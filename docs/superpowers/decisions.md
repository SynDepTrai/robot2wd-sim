# Quyết định đã đưa ra và việc còn lại (giai đoạn mô phỏng)

Ngày: 2026-12-15 · Nhánh: `feat/robot2wd-simulation`. Gom từ ledger của kế hoạch trước khi xoá ledger.
Mỗi mục ghi quyết định, lý do và chi phí nếu sai.

## 1. Quyết định (Ruling)

**Môi trường**
1. Cài ROS qua mirror `ftp.osuosl.org/pub/ros/packages.ros.org` vì `packages.ros.org` trả chứng chỉ TLS sai tên trong sandbox
   (người dùng đã duyệt thêm host). Trên máy thường đặt `ROS_APT_BASE` mặc định của ROS. Chi phí nếu sai: không.
2. Chuyển alternative `/usr/bin/python3` về 3.12 bằng `scripts/sandbox_use_python312.sh`, chỉ trong sandbox (mặc định là 3.13 nên
   `colcon`/`ros2` không nạp được `rclpy`). Pi 4 / Ubuntu 24.04 chuẩn đã là 3.12.

**Mô phỏng và robot**
3. Test đo tốc độ theo dấu thời gian odom (đồng hồ sim), không theo 5 giây thật, vì Gazebo render phần mềm có thể chậm hơn thời gian thực.
4. Các topic của Gazebo dùng tên tuyệt đối (`/cmd_vel`, `/scan`, `/imu/data`, ...) để tránh tên theo phạm vi model.
5. Thêm node `odom_noise` chỉ dùng trong sim, vì odom của Gazebo hoàn hảo và không có covariance, làm phần dung hợp IMU và đánh giá vô nghĩa.
   **Bản đầu có lỗi** (nhiễu chỉ vào pose, không vào twist nên EKF không nhận được); đã sửa sau review, số liệu cũ không còn giá trị.
6. Thêm `chassis_cg_x = 0.04 m` (trọng tâm lệch về phía bánh mắt trâu): bản đầu để trọng tâm ngay trục bánh, robot sim bị ngửa ra sau khi phanh
   (~14°). Robot thật cũng phải cân bằng như vậy. Giá trị 0,04 là giả định.
7. Vị trí thật (ground truth) lấy qua plugin `PosePublisher` → `/ground_truth/pose`, vì cầu nối `Pose_V → TFMessage` để trống tên frame. Chỉ có trong sim.

**SLAM và Nav2**
8. Kiểm tra độ chính xác map bằng khoảng cách ô bị chiếm tới viền hộp ≤ 0,15 m, không dùng trọng tâm (hộp chỉ thấy một phần thì trọng tâm lệch tới 0,2 m).
9. Controller: RegulatedPurePursuit thay vì MPPI/DWB (nhẹ hơn cho Pi 4 và robot chậm). Chi phí nếu sai: đổi khối plugin trong `nav2_params.yaml`.
10. Costmap dùng footprint đa giác thay vì `robot_radius`. Bản đầu 0,25 × 0,20 m **thiếu bánh xe**; sau review là 0,25 × 0,26 m.
11. `planner tolerance` 0,1 m để đích nằm trong hộp thất bại thay vì trượt sang ô trống kề bên.
12. Test đích không tới được kỳ vọng `TaskResult.FAILED` (tên của `nav2_simple_commander` cho `ABORTED`).
13. AMCL **không** tự đặt pose ban đầu (robot thật có thể ở bất cứ đâu). Tham số launch `set_initial_pose:=true` chỉ dùng trong sim; costmap chờ TF
    `map→odom` tối đa 300 s thay vì thoát. (Bản đầu đặt mặc định (0,0,0), bị review loại.)
14. Kiểm tra `inf` ở tầm tối đa của LiDAR bằng test cấu hình (`inf_is_valid: true`, `obstacle_max_range ≤ 6`), không bằng test hành vi trong sim,
    vì phòng kín có đường chéo 8,5 m < 12 m nên Gazebo không bao giờ sinh `inf`. Chi phí nếu sai: chưa thử với A1M8 thật.

**Ứng dụng và đánh giá**
15. Test tích hợp tuần tra nằm ở `robot2wd_bringup/test` (fixture sim và Nav2 ở đó), không ở `robot2wd_apps/test` như kế hoạch.
16. `patrol` trả mã 0 kể cả khi một số điểm thất bại (ghi `PATROL_RESULT ok=False` và `PATROL_SUMMARY`), mã 2 chỉ khi cấu hình sai.
17. UMBmark bắt đầu ở (−0,5, 0,2), cạnh 1,5 m: vừa cho cả hai chiều mà không chạm hộp; robot được đặt bằng `set_pose`.
18. So sánh EKF có/không IMU bằng hai EKF chạy song song trong cùng một lần chạy (cùng chuỗi nhiễu), cần `odom_ang_bias` để thấy khác biệt.
19. IMU covariance không được cầu nối Gazebo điền; **chưa điều tra**. Có thể giải thích vì sao IMU chỉ cải thiện vừa phải (0,45 so với 0,68 rad).
    Kết luận về lợi ích của IMU là tạm thời.

**Hạ tầng test**
22. Hàm `start_nav()` trong `conftest.py` thử lại khởi động Nav2 tối đa 3 lần nếu `lifecycle_manager_localization` không active sau 60 s. Nguyên nhân gốc là
    phản hồi dịch vụ `map_server/change_state` bị mất lúc khởi động khi CPU bận (lỗi khám phá DDS/Nav2, thấy ở 2 lần chạy). Chi phí nếu sai: test có thể che một lỗi treo
    khởi động thật; README mô tả cách nhận biết và relaunch.

**Robot thật**
20. `real.launch.py` khởi chạy `sllidar_node` trực tiếp thay vì include `sllidar_a1_launch.py`, để `--show-args` chạy được trên máy không có `sllidar_ros2`.
    Cần kiểm tra thông số (baud 115200, `scan_mode Sensitivity`) trên Pi.
21. Bước cuối "colcon test" của kế hoạch thay bằng `pytest src` (chạy mọi test kể cả tích hợp sim).

## 2. Kết quả review độc lập

Reviewer (mô hình mạnh nhất, ngữ cảnh mới) kết luận ban đầu "No / with fixes": 1 Critical, 8 Important, 14 Minor. Critical và Important đã sửa trong một đợt
sửa, mỗi lỗi có test thất bại trước:
- C1 nhiễu odometry không tới EKF → `test_published_twist_*`.
- I1 đích bị từ chối/quá hạn bị tính là thành công → `test_navigate.py`.
- I2 `-p goal_timeout:=150` làm sập patrol → 3 test CLI.
- I3 AMCL giả định pose → `test_nav_startup.py`, `test_params_consistency.py`.
- I4 footprint thiếu bánh xe → `test_footprint_covers_chassis_and_wheels`.
- I5 "nguồn thông số duy nhất" không đúng → test nhất quán + sửa tài liệu.
- I6 script cài đặt cứng `amd64` → `test_setup_script_is_not_hard_coded_to_amd64`.
- I7 script treo khi sim không chạy → `test_eval_cli.py`, `test_scripts.py`.
- I8 dung sai test nới lỏng, thiếu test kẹp tốc độ góc/lùi → siết lại và thêm test (có kiểm tra đột biến).

## 3. Việc nhỏ từng hoãn (cập nhật 2026-12-16)

Tất cả các mục do reviewer nêu đã được xử lý, mỗi mục có test:

| Mục | Cách xử lý |
|---|---|
| Test mô phỏng dùng chung sim, phụ thuộc thứ tự | Fixture `robot_at_origin` đặt lại robot trước mỗi test; ngưỡng LiDAR siết lại > 1 m |
| `test_slam.py` thiếu SIGKILL dự phòng | Teardown chung trong `conftest.py` dừng cả nhóm tiến trình |
| `pkill` có thể giết Gazebo/EKF khác của người dùng | Mẫu chỉ khớp `robot2wd_bringup/worlds/` và EKF của dự án; script smoke có SIGKILL |
| Chưa giới hạn tốc độ từng bánh | Node `wheel_limiter` chép đúng `Kinematics::calculateRPM` của firmware (thu nhỏ cả v và w) |
| Launch dùng chung mặc định `use_sim_time:=true` | Mặc định `false`; mọi chỗ chạy mô phỏng truyền `true` |
| IMU mô phỏng không có gyro bias | `imu_gyro_bias` 0,003 rad/s (bias còn lại sau `CalibrateGyro()` của firmware) |
| Giả định LiDAR nằm cứng trong xacro | `lidar_x`, `lidar_yaw` trong `robot_params.yaml` |
| Bộ đọc waypoint gây traceback, bỏ qua khoá lạ | Báo `WaypointError` rõ ràng; khoá lạ bị từ chối |
| `patrol` chờ Nav2 vô hạn, trả 0 khi mọi điểm thất bại | `nav2_timeout`; mã thoát 3 khi mọi điểm thất bại |
| `nav2_params.yaml` còn sót | `base_footprint` ở mọi node (kể cả `docking_server`), docking ≤ 0,14 m/s, bỏ `loopback_simulator` |
| `ekf.yaml` chưa ràng buộc vy = 0 | Đã fuse vy như linorobot2 |
| `odom_noise` trôi khi đứng yên | Bias chỉ có khi robot chuyển động |
| Test thiếu map kiểm tra lỏng | Kiểm tra đúng thông báo lỗi |

Còn lại (chấp nhận, ghi nhận): `LIBGL_ALWAYS_SOFTWARE=1` vẫn ép trong `env.sh` và `sim.launch.py` (an toàn cho máy không GPU,
chậm hơn trên máy có GPU); `odom_noise` với `seed=0` không tái lập được (dùng `odom_seed` > 0 khi cần lặp lại);
giả định hình học khác (offset bánh mắt trâu, khối lượng bánh) vẫn trong xacro.

## 4. Chưa kiểm chứng (cần phần cứng)

Build firmware, số xung encoder (`COUNTS_PER_REV`), chiều quay motor/encoder, chiều trục IMU, hướng 0° của LiDAR, các giả định trong bảng README mục 5.

**Sửa nhận định sai trước đây:** tài liệu từng ghi checklist BOM "mâu thuẫn" về L298N. Đọc mã nguồn linorobot2_hardware (nhánh jazzy)
cho thấy `USE_GENERIC_2_IN_MOTOR_DRIVER` dùng 2 chân hướng + PWM vào ENA/ENB, tức là phải tháo jumper: checklist đúng.
Cũng đã đối chiếu: topic `/odom/unfiltered`, `/imu/data` (MPU6050 tự bật `USE_FAKE_MAG`), `/cmd_vel`, baud 921600, và
sllidar không nên đặt `scan_mode` cho A1 (đã sửa `real.launch.py`).

## 5. Đợt chuẩn bị phần cứng (2026-12-16)

Đối chiếu với mã nguồn linorobot2_hardware, linorobot2 (nhánh jazzy) và sllidar_ros2, rồi chạy thật `scripts/setup_robot.sh`:
- `real.launch.py` đặt `scan_mode: Sensitivity` cho A1M8: chế độ không có trong danh sách của thiết bị thì `sllidar_node` dừng quét.
  Đã bỏ (launch A1 chính thức cũng không truyền), dùng chế độ quét điển hình.
- Baud micro-ROS agent 115200 → 921600 cho khớp `BAUDRATE` của firmware và launch của linorobot2.
- EKF thêm ràng buộc vy = 0 như `linorobot2_base/config/ekf.yaml`.
- `package.xml` khai báo khoá rosdep không tồn tại `ament_python`, làm rosdep (và `create_agent_ws.sh`) dừng. Đã bỏ.
- `setup_robot.sh` bản đầu build lại cả workspace với `--symlink-install`, xung đột với `micro_ros_msgs` đã build thường. Đã giới hạn ở 3 package robot2wd.
- Cấu hình Pico mẫu của linorobot2 có chân trùng (GP6 vừa là encoder 1 vừa là IN_A motor 2); cấu hình của robot2wd gán chân riêng và có test.
- Kết quả chạy thử `real.launch.py` không có phần cứng: đủ 5 node khởi động; `micro_ros_agent` chờ cổng Pico;
  `sllidar_node` **thoát** khi không có LiDAR (không tự khởi động lại). Nếu cắm LiDAR sau khi launch thì phải launch lại.
- Chưa build được firmware (sandbox không tải được toolchain PlatformIO): chỉ kiểm tra bằng bộ tiền xử lý C và test.

## 6. Firmware, số liệu, CI (2026-12-16)

- Firmware linorobot2_hardware (commit `3d18632`) cùng `test_motors`, `calibration`, `test_sensors` build thành công cho Pico với
  `firmware/robot2wd_pico_config.h`. Cần mở registry PlatformIO (`api.registry.platformio.org`, `api.registry.nm1.platformio.org`,
  `dl.registry.platformio.org`): đã tạo môi trường riêng `robot2wd-sim` thay vì thêm vào môi trường Default.
- Giả thuyết cũ "covariance IMU không được điền" **sai**: covariance có điền (2,5e-5). Nguyên nhân thật là EKF lấy trung bình
  hai nguồn vận tốc góc có covariance xấp xỉ nhau nên giữ lại phần lớn bias encoder; kiểm chứng bằng biến thể `ekf_imu_yaw`.
- Không đổi `ekf.yaml` mặc định cho robot thật, vì IMU mô phỏng không có gyro bias; khuyến nghị đo cả hai cấu hình trên robot thật.
- CI GitHub Actions: test không cần Gazebo (`pytest -m "not sim"`) và build firmware Pico.

## 7. HuskyLens (2026-12-16)

- Dùng HuskyLens thế hệ 1 (SEN0305), thuật toán Tag Recognition, nối I2C của Pi (không qua Pico). Giao thức theo tài liệu
  chính thức v0.5.1; khung mẫu ARROW trong tài liệu ghi checksum 0x5A, đúng là 0x59 (đã đối chiếu thư viện C chính thức).
- Gazebo không mô phỏng được HuskyLens: `huskylens_sim` dùng vị trí thật + bản đồ tag + camera lỗ kim. Không mô phỏng che khuất,
  ánh sáng, nhận nhầm. Góc nhìn 60° và tầm 1,5 m là giả định (trang sản phẩm không ghi).
- Mức điện áp kéo lên I2C của HuskyLens chưa kiểm chứng: tài liệu yêu cầu đo trước khi nối vào chân 3,3 V của Pi.
- Test kẹp tốc độ góc: robot mô phỏng quay thật ~1,12 rad/s khi lệnh 1,0 (điểm tiếp đất ở mép trong bánh rộng 3 cm làm khoảng cách
  bánh hiệu dụng ngắn lại). Ngưỡng nâng 1,1 → 1,2; khoảng thời gian đo lấy từ message vị trí thật. Robot thật cần hiệu chỉnh
  `LR_WHEELS_DISTANCE` bằng phép quay 360° (bước 4 trong bring-up).

## 8. Phần cứng chuẩn (2026-12-22)

Nhóm gửi bảng thông số đo trên xe thật; nó thay cho các giá trị suy từ BOM ở các mục trên.

- Động cơ 130 rpm (không phải 50), 1980 xung/vòng, encoder 3,3 V nối thẳng, sơ đồ chân Pico mới (ENB ở GP15).
- Trục bánh cách đuôi xe 75 mm nên footprint, hộp lọc LiDAR và khối khung trong URDF không còn đối xứng quanh `base_link`.
- `max_linear` 0,14 → 0,25 m/s: động cơ cho phép 0,376 m/s, nhưng giữ mức mà robot vẫn vừa chạy vừa quay 1,0 rad/s được
  (bánh ngoài 107 rpm < 110,5 rpm) và còn dư cho sụt áp L298N. Có thể tăng sau khi thử trên sàn.
- `imu_yaw` = −90°: EKF chỉ dùng vận tốc góc Z nên không ảnh hưởng kết quả, nhưng TF phải đúng nếu sau này dùng gia tốc.
- HuskyLens chuyển từ I2C sang USB (3000000 baud, DTR/RTS tắt); đã bỏ code I2C.
- HuskyLens và bộ chuyển của A1M8 cùng 10c4:ea60: luật udev phân biệt bằng số serial; cổng mặc định của `real.launch.py` là tên udev,
  không còn `/dev/ttyUSB0`.
- Repo công khai: không ghi mật khẩu, tên Wi-Fi hay IP của Pi.
- `default_server_timeout` của Nav2 20 → 200 ms: khi chạy 3 mô phỏng cùng lúc, 0/20 đích thành công, mỗi đích một lỗi
  "Timed out while waiting for action server". Chạy riêng thì không lỗi. Với 200 ms, hai mô phỏng Nav2 song song đều qua. Pi 4 cũng có thể
  bận CPU như vậy.
