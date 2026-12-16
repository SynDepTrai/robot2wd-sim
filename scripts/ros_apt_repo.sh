# Dùng chung (source): thêm kho apt ROS 2 cho Ubuntu 24.04, đúng kiến trúc máy (amd64 laptop, arm64 Pi 4).
# ROS_APT_BASE mặc định là mirror OSUOSL (packages.ros.org trả sai chứng chỉ TLS trong sandbox cloud);
# trên máy thường có thể đặt ROS_APT_BASE=http://packages.ros.org/ros2/ubuntu.
add_ros_apt_repo() {
  local sudo_cmd="$1"
  local base="${ROS_APT_BASE:-https://ftp.osuosl.org/pub/ros/packages.ros.org/ros2/ubuntu}"
  export DEBIAN_FRONTEND=noninteractive
  $sudo_cmd apt-get update -qq
  $sudo_cmd apt-get install -y -qq curl gnupg ca-certificates software-properties-common
  $sudo_cmd add-apt-repository -y universe >/dev/null
  $sudo_cmd install -d /etc/apt/keyrings
  curl -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key | $sudo_cmd tee /etc/apt/keyrings/ros-archive-keyring.gpg >/dev/null
  echo "deb [arch=$(dpkg --print-architecture) signed-by=/etc/apt/keyrings/ros-archive-keyring.gpg] ${base} noble main" \
    | $sudo_cmd tee /etc/apt/sources.list.d/ros2.list >/dev/null
  $sudo_cmd apt-get update -qq
}
