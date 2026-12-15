# Robot 2WD Simulation Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Bộ code ROS 2 mô phỏng robot 2WD (thông số theo BOM) chạy SLAM, AMCL, Nav2, tuần tra waypoint và đánh giá số liệu, chuyển sang robot thật bằng cách đổi launch.

**Architecture:** Một file thông số duy nhất (`robot_params.yaml`) sinh URDF/SDF và config Nav2/EKF. Gazebo Harmonic (headless) cung cấp `/scan`, `/imu/data`, `/odom/unfiltered` qua `ros_gz_bridge`; phần còn lại (EKF, slam_toolbox, AMCL, Nav2) là node ROS 2 giống hệt trên robot thật. Ứng dụng (patrol, eval) chỉ nói chuyện qua topic/action chuẩn.

**Tech Stack:** Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic (`ros_gz`), Nav2, slam_toolbox, robot_localization, Python 3 (rclpy, pytest, numpy), colcon.

**Spec:** `docs/superpowers/specs/2026-12-15-robot2wd-simulation-design.md`

## Global Constraints

- Bánh đường kính **0,065 m**; track (tâm–tâm) **0,23 m** (0,26 m mép–mép trừ bề rộng bánh 0,03 m, cả hai do người dùng đo).
- Tốc độ tối đa mọi nơi (Nav2, teleop, sim): **0,14 m/s** tuyến tính; tối đa góc **1,0 rad/s**.
- LiDAR A1M8: 360°, tầm 0,15–12 m, 5,5 Hz, 360 mẫu/vòng tối thiểu; đặt `LINOROBOT2_LASER_SENSOR=a1` ở phía thật.
- Khung 0,20 × 0,25 m; LiDAR cao 0,12 m (giả định).
- Mọi node dùng `use_sim_time` qua một launch argument duy nhất.
- Mọi giả định phải nằm trong `robot_params.yaml` kèm comment `# ASSUMPTION`.

## Review Focus

1. Sim phải chạy được không GPU, nếu không thì kết thúc rõ ràng (spike Task 0 quyết định đi tiếp hay chuyển phương án).
2. LiDAR trả `inf`/`NaN` ở tầm tối đa: costmap và SLAM không được treo hay tạo vật cản ảo.
3. Đích Nav2 nằm trong vật cản hoặc không tới được: patrol phải báo thất bại và đi tiếp điểm kế, không treo.
4. File waypoint rỗng, tên trùng, hoặc thiếu map: báo lỗi rõ ràng, không crash khó hiểu.
5. `cmd_vel` lớn hơn giới hạn: robot sim bị kẹp ở 0,14 m/s, không chạy nhanh hơn robot thật.

---

### Task 0: Khởi tạo repo và spike môi trường

**Files:**
- Create: `scripts/setup_sim_env.sh`, `scripts/smoke_gz_lidar.sh`, `.gitignore`

**Interfaces:**
- Produces: môi trường có `ros2`, `gz`, `colcon` trên PATH; script smoke trả exit code 0 khi `/scan` có dữ liệu.

- [ ] **Step 1:** `git init` trong `/home/user/robot2wd_ws`, thêm `.gitignore` (build/, install/, log/, maps cache), commit đầu tiên.
- [ ] **Step 2:** Viết `scripts/setup_sim_env.sh` cài ros-jazzy-ros-base, ros-gz, nav2-bringup, slam-toolbox, robot-localization, colcon, xacro; dùng repo `packages.ros.org`.
- [ ] **Step 3:** Viết `scripts/smoke_gz_lidar.sh` chạy world tối thiểu có 1 LiDAR (`gpu_lidar`) bằng `gz sim -s -r --headless-rendering` và đợi tối đa 60 giây thông điệp đầu trên `/scan`.
- [ ] **Step 4:** Chạy smoke. Expected: exit 0, in số mẫu và tần số đo được. **Cổng quyết định:** nếu sau khi thử `LIBGL_ALWAYS_SOFTWARE=1` và `--headless-rendering` vẫn không ra dữ liệu, dừng lại và báo người dùng chuyển sang phương án 2 (bộ mô phỏng Python) chỉ cho Task 5.
- [ ] **Step 5:** Commit.

### Task 1: Gói mô tả robot (`robot2wd_description`)

**Files:**
- Create: `src/robot2wd_description/config/robot_params.yaml`, `src/robot2wd_description/urdf/robot2wd.urdf.xacro`, `src/robot2wd_description/robot2wd_description/params.py`
- Test: `src/robot2wd_description/test/test_description.py`

**Interfaces:**
- Produces: `load_params(path: str | None = None) -> RobotParams` (dataclass: `wheel_diameter, track, max_linear, max_angular, lidar_height, lidar_range_min, lidar_range_max, lidar_hz, chassis_x, chassis_y`); xacro nhận đường dẫn yaml và sinh URDF có link `base_footprint`, `base_link`, `laser`, `imu_link` và joint `left_wheel_joint`, `right_wheel_joint`.

- [ ] **Step 1:** Viết test `test_params_match_spec` (wheel_diameter == 0.065, track == 0.23, max_linear == 0.14) và `test_urdf_has_required_links` (parse xacro bằng `xacro` rồi kiểm các link/joint trên, khoảng cách y giữa 2 bánh == track).
- [ ] **Step 2:** Chạy `pytest src/robot2wd_description/test -v`. Expected: FAIL (thiếu file).
- [ ] **Step 3:** Cài `robot_params.yaml` với giá trị trong Global Constraints, comment `# ASSUMPTION` cho lidar_height; cài `load_params`; viết xacro đọc cùng yaml (diff-drive plugin cho Gazebo dùng đúng `track` và `wheel_diameter`, kẹp `max_linear`).
- [ ] **Step 4:** Chạy lại test. Expected: PASS.
- [ ] **Step 5:** Commit.

### Task 2: Mô phỏng cơ bản (`robot2wd_bringup` sim)

**Files:**
- Create: `src/robot2wd_bringup/worlds/room.sdf`, `src/robot2wd_bringup/launch/sim.launch.py`, `src/robot2wd_bringup/config/bridge.yaml`
- Test: `src/robot2wd_bringup/test/test_sim_smoke.py`

**Interfaces:**
- Consumes: `load_params` và xacro từ Task 1.
- Produces: launch `sim.launch.py` (args: `headless:=true`, `use_sim_time:=true`) phát `/scan` (`sensor_msgs/LaserScan`), `/imu/data` (`Imu`), `/odom/unfiltered` (`Odometry`), `/tf`, nhận `/cmd_vel`. Phòng 6 × 6 m có vài vật cản hộp.

- [ ] **Step 1:** Viết test tích hợp `test_sim_publishes_sensors` (trong 30 s nhận ≥1 thông điệp mỗi topic trên), `test_odom_matches_cmd` (gửi 0,10 m/s trong 5 s, quãng đường odom 0,5 ± 0,05 m), `test_cmd_vel_clamped` (gửi 1,0 m/s, tốc độ đo được ≤ 0,15 m/s).
- [ ] **Step 2:** Chạy. Expected: FAIL.
- [ ] **Step 3:** Cài world, bridge và launch; lidar `gpu_lidar` dùng thông số từ `robot_params.yaml`; IMU có nhiễu gaussian (gyro σ ≈ 0,005 rad/s, accel σ ≈ 0,05 m/s², ghi `# ASSUMPTION`).
- [ ] **Step 4:** Chạy lại. Expected: PASS.
- [ ] **Step 5:** Commit.

### Task 3: EKF + SLAM

**Files:**
- Create: `config/ekf.yaml`, `config/slam_toolbox.yaml`, `launch/slam.launch.py`, `scripts/explore_and_save_map.py`
- Test: `test/test_slam.py`

**Interfaces:**
- Produces: `/odom` (đã dung hợp encoder + IMU) và TF `odom→base_footprint`; `slam.launch.py` chạy slam_toolbox online async; `explore_and_save_map.py --out maps/room` lái robot theo đường lập trình sẵn rồi lưu `maps/room.yaml/.pgm`.

- [ ] **Step 1:** Test `test_map_saved_and_reasonable`: chạy sim + slam + script lái; file map tồn tại, tỉ lệ ô known ≥ 70% phòng, và vị trí 3 hộp vật cản lệch ≤ 0,15 m so với world.
- [ ] **Step 2:** Chạy. Expected: FAIL.
- [ ] **Step 3:** Cấu hình EKF (2D, fuse vx/vyaw từ odom, yaw rate từ IMU; không dùng accel); cấu hình slam_toolbox với `max_laser_range` 12 và độ phân giải 0,05 m; script lái đi chậm ≤ 0,14 m/s.
- [ ] **Step 4:** Chạy lại. Expected: PASS. Lưu `maps/room.*` vào repo làm fixture cho Task 4–6.
- [ ] **Step 5:** Commit.

### Task 4: AMCL + Nav2

**Files:**
- Create: `config/nav2_params.yaml`, `launch/nav.launch.py`
- Test: `test/test_nav.py`

**Interfaces:**
- Consumes: `maps/room.yaml` (Task 3), EKF.
- Produces: `nav.launch.py` (args: `map:=`, `use_sim_time`) khởi động AMCL + Nav2 với controller giới hạn 0,14 m/s, `robot_radius` ≥ 0,17 m (nửa đường chéo khung), footprint khớp khung 0,20 × 0,25 m.

- [ ] **Step 1:** Test `test_reach_goal` (đặt pose ban đầu, gửi NavigateToPose tới 3 đích, mỗi lần tới trong 0,15 m và 15° trong 120 s), `test_unreachable_goal_fails_cleanly` (đích trong hộp: action kết thúc `ABORTED`, không treo), `test_missing_map_errors` (không truyền map: launch báo lỗi rõ ràng).
- [ ] **Step 2:** Chạy. Expected: FAIL.
- [ ] **Step 3:** Cấu hình Nav2 (controller MPPI hoặc DWB, ghi lựa chọn trong README), costmap dùng `/scan` với `obstacle_max_range` ≤ 6 m và `raytrace_max_range` ≤ 8 m, xử lý `inf` đúng.
- [ ] **Step 4:** Chạy lại. Expected: PASS.
- [ ] **Step 5:** Commit.

### Task 5: Node tuần tra (`robot2wd_apps`)

**Files:**
- Create: `src/robot2wd_apps/robot2wd_apps/waypoints.py`, `src/robot2wd_apps/robot2wd_apps/patrol.py`, `config/waypoints.yaml`
- Test: `src/robot2wd_apps/test/test_waypoints.py`, `src/robot2wd_apps/test/test_patrol_sim.py`

**Interfaces:**
- Produces: `load_waypoints(path: str) -> list[Waypoint]` (`Waypoint(name: str, x: float, y: float, yaw: float)`; raise `WaypointError` khi file rỗng, thiếu trường hoặc tên trùng); `patrol` node (`ros2 run robot2wd_apps patrol --ros-args -p waypoints:=<yaml> -p loops:=N`) đi qua các điểm theo thứ tự, bỏ qua điểm thất bại và ghi log kết quả từng điểm.

- [ ] **Step 1:** Test đơn vị `test_load_valid`, `test_empty_file_raises`, `test_duplicate_name_raises`, `test_missing_field_raises`; test tích hợp `test_patrol_skips_failed_point` (một điểm trong vật cản: patrol vẫn hoàn thành các điểm còn lại, log ghi điểm lỗi).
- [ ] **Step 2:** Chạy. Expected: FAIL.
- [ ] **Step 3:** Cài `waypoints.py` và `patrol.py` bằng `nav2_simple_commander`.
- [ ] **Step 4:** Chạy lại. Expected: PASS.
- [ ] **Step 5:** Commit.

### Task 6: Đánh giá số liệu (hướng C)

**Files:**
- Create: `src/robot2wd_apps/robot2wd_apps/metrics.py`, `src/robot2wd_apps/robot2wd_apps/eval_umbmark.py`, `eval_nav.py`, `eval_ekf_compare.py`
- Test: `src/robot2wd_apps/test/test_metrics.py`

**Interfaces:**
- Produces: `umbmark_error(start: tuple[float, float], end: tuple[float, float]) -> float` (khoảng cách cuối–đầu, m); `success_rate(results: list[bool]) -> float`; `position_error(estimated: np.ndarray, truth: np.ndarray) -> dict` (`mean`, `rms`, `max`); các script `eval_*` ghi CSV vào `results/` và in bảng tóm tắt.

- [ ] **Step 1:** Test đơn vị trên dữ liệu tổng hợp: `test_umbmark_zero_error`, `test_success_rate_empty_raises`, `test_position_error_known_values` (sai số cố định 0,1 m → mean = rms = max = 0,1).
- [ ] **Step 2:** Chạy. Expected: FAIL.
- [ ] **Step 3:** Cài `metrics.py`; script `eval_umbmark` chạy hình vuông 1,5 m theo cả hai chiều trong sim; `eval_nav` chạy N đích ngẫu nhiên trong vùng trống; `eval_ekf_compare` chạy cùng kịch bản với và không có IMU trong EKF rồi so sánh sai số yaw.
- [ ] **Step 4:** Chạy lại test đơn vị. Expected: PASS; chạy mỗi script một lần với N nhỏ để kiểm tra pipeline.
- [ ] **Step 5:** Commit.

### Task 7: Launch cho robot thật và README

**Files:**
- Create: `src/robot2wd_bringup/launch/real.launch.py`, `README.md`
- Test: `src/robot2wd_bringup/test/test_real_launch.py`

**Interfaces:**
- Consumes: mọi launch trước.
- Produces: `real.launch.py` chạy micro-ROS agent (serial `/dev/ttyACM0`, tham số), `sllidar_ros2` (A1M8), `robot_state_publisher`, EKF, rồi Nav2 hoặc SLAM theo argument `mode:=slam|nav`; README hướng dẫn chạy sim và robot thật, bảng giả định cần đo lại, và nhắc điểm mâu thuẫn cấu hình L298N.

- [ ] **Step 1:** Test `test_real_launch_args` (`ros2 launch ... --show-args` liệt kê `mode`, `serial_port`, `map`) và `test_real_launch_has_no_gazebo` (không chứa node Gazebo).
- [ ] **Step 2:** Chạy. Expected: FAIL.
- [ ] **Step 3:** Cài launch và README.
- [ ] **Step 4:** Chạy lại. Expected: PASS. Chạy toàn bộ `colcon test` một lần cuối.
- [ ] **Step 5:** Commit.
