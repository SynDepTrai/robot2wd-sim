#!/usr/bin/env bash
# Cài phần mềm cho robot thật: Raspberry Pi 4, Ubuntu 24.04 Server (arm64). Không cài trình mô phỏng.
#   ROS 2 Jazzy ros-base, Nav2, slam_toolbox, robot_localization, xacro
#   + build từ mã nguồn micro_ros_agent và sllidar_ros2 (Jazzy chưa có gói apt cho hai gói này)
#   + luật udev cho /dev/robot2wd_pico và /dev/robot2wd_lidar
# Cách dùng (user thường có sudo, hoặc root): bash scripts/setup_robot.sh
set -eo pipefail
WS="$(cd "$(dirname "$0")/.." && pwd)"
SUDO=""; [ "$(id -u)" -ne 0 ] && SUDO="sudo"
source "$WS/scripts/ros_apt_repo.sh"
add_ros_apt_repo "$SUDO"

$SUDO apt-get install -y -qq \
  ros-jazzy-ros-base ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox \
  ros-jazzy-robot-localization ros-jazzy-xacro ros-jazzy-teleop-twist-keyboard ros-jazzy-vision-msgs ros-jazzy-laser-filters \
  python3-colcon-common-extensions python3-rosdep python3-vcstool python3-pytest python3-numpy python3-smbus2 i2c-tools git

[ -f /etc/ros/rosdep/sources.list.d/20-default.list ] || $SUDO rosdep init
rosdep update

source /opt/ros/jazzy/setup.bash
TP="$WS/src/third_party"
mkdir -p "$TP"
[ -d "$TP/micro_ros_setup" ] || git clone --depth 1 -b jazzy https://github.com/micro-ROS/micro_ros_setup.git "$TP/micro_ros_setup"
[ -d "$TP/sllidar_ros2" ] || git clone --depth 1 https://github.com/Slamtec/sllidar_ros2.git "$TP/sllidar_ros2"

cd "$WS"
# chỉ mã nguồn bên thứ ba: package.xml của robot2wd_bringup khai báo gói Gazebo (cho sim), không cần trên Pi
rosdep install --from-paths src/third_party --ignore-src -y -r
colcon build --packages-select micro_ros_setup sllidar_ros2
source install/setup.bash
# Như linorobot2/install.bash, nhưng tạo agent trong src/third_party/agent: create_agent_ws.sh chạy rosdep trên đúng
# thư mục đích, nên không quét package của robot2wd (robot2wd_bringup khai báo gói Gazebo cho sim).
[ -d "$TP/agent/uros/micro-ROS-Agent" ] || ros2 run micro_ros_setup create_agent_ws.sh src/third_party/agent
ros2 run micro_ros_setup build_agent.sh

colcon build --symlink-install --packages-select robot2wd_description robot2wd_bringup robot2wd_apps robot2wd_vision
$SUDO install -m 644 "$WS/scripts/udev/99-robot2wd.rules" /etc/udev/rules.d/99-robot2wd.rules
($SUDO udevadm control --reload-rules && $SUDO udevadm trigger) || echo "udev chưa nạp lại được (bình thường trong container)"
# HuskyLens nối I2C của Pi: user thường cần nhóm i2c để mở /dev/i2c-1
[ -n "$SUDO" ] && $SUDO usermod -aG i2c "$USER" || true
echo "ROBOT_SETUP_OK"
