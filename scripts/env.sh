# source scripts/env.sh : môi trường ROS 2 Jazzy dùng Python 3.12 hệ thống
export PATH=/usr/bin:$PATH  # sandbox: chạy scripts/sandbox_use_python312.sh trước
source /opt/ros/jazzy/setup.bash
[ -f "$(dirname "${BASH_SOURCE[0]}")/../install/setup.bash" ] && source "$(dirname "${BASH_SOURCE[0]}")/../install/setup.bash"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}  # khớp domain mặc định 0 của firmware linorobot2_hardware trên Pico
export LIBGL_ALWAYS_SOFTWARE=1
