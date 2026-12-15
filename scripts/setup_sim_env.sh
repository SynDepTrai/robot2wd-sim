#!/usr/bin/env bash
# Cài ROS 2 Jazzy + Gazebo Harmonic + Nav2 cho mô phỏng (Ubuntu 24.04, chạy bằng root).
# ROS_APT_BASE: mặc định dùng mirror OSUOSL vì packages.ros.org trả sai chứng chỉ TLS trong sandbox.
set -euo pipefail
ROS_APT_BASE="${ROS_APT_BASE:-https://ftp.osuosl.org/pub/ros/packages.ros.org/ros2/ubuntu}"
export DEBIAN_FRONTEND=noninteractive

apt-get update -qq
apt-get install -y -qq curl gnupg ca-certificates software-properties-common
add-apt-repository -y universe >/dev/null

install -d /etc/apt/keyrings
curl -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /etc/apt/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/etc/apt/keyrings/ros-archive-keyring.gpg] ${ROS_APT_BASE} noble main" \
  > /etc/apt/sources.list.d/ros2.list
apt-get update -qq

apt-get install -y -qq \
  ros-jazzy-ros-base ros-jazzy-ros-gz ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
  ros-jazzy-slam-toolbox ros-jazzy-robot-localization ros-jazzy-xacro \
  ros-jazzy-teleop-twist-keyboard ros-jazzy-tf-transformations \
  python3-colcon-common-extensions python3-pytest python3-numpy \
  libegl1 libegl-mesa0 libgl1-mesa-dri mesa-vulkan-drivers xvfb
echo "SETUP_OK"
