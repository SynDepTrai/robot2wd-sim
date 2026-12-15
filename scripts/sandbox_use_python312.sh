#!/usr/bin/env bash
# Chỉ cần trong sandbox: /usr/bin/python3 đang trỏ về 3.13, trong khi ROS 2 Jazzy dựng cho 3.12.
# Trên Ubuntu 24.04 chuẩn (laptop / Pi) mặc định đã là 3.12, không cần chạy script này.
set -euo pipefail
update-alternatives --list python3 | grep -q python3.12 || update-alternatives --install /usr/bin/python3 python3 /usr/bin/python3.12 1
update-alternatives --set python3 /usr/bin/python3.12
/usr/bin/python3 --version
