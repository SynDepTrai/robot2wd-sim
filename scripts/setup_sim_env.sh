#!/usr/bin/env bash
# Cài ROS 2 Jazzy + Gazebo Harmonic + Nav2 cho mô phỏng (Ubuntu 24.04, chạy bằng root).
# Kho apt ROS: scripts/ros_apt_repo.sh (ROS_APT_BASE để đổi mirror).
set -euo pipefail
source "$(dirname "$0")/ros_apt_repo.sh"
add_ros_apt_repo ""

apt-get install -y -qq \
  ros-jazzy-ros-base ros-jazzy-ros-gz ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
  ros-jazzy-slam-toolbox ros-jazzy-robot-localization ros-jazzy-xacro \
  ros-jazzy-teleop-twist-keyboard ros-jazzy-tf-transformations ros-jazzy-rviz2 \
  python3-colcon-common-extensions python3-pytest python3-numpy \
  libegl1 libegl-mesa0 libgl1-mesa-dri mesa-vulkan-drivers xvfb
echo "SETUP_OK"
