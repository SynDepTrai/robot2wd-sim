#!/usr/bin/env bash
# Tạo lại bản đồ phòng mô phỏng: sim + EKF + slam_toolbox, robot chạy một vòng rồi lưu src/robot2wd_bringup/maps/room.*
set -eo pipefail
cd "$(dirname "$0")/.."
source scripts/env.sh
OUT=src/robot2wd_bringup/maps/room
mkdir -p "$(dirname "$OUT")"
cleanup() { pkill -INT -f "ros2 launch robot2wd_bringup" 2>/dev/null || true; sleep 3; pkill -f "gz sim" 2>/dev/null || true; }
trap cleanup EXIT
setsid ros2 launch robot2wd_bringup sim.launch.py headless:=true > /tmp/make_map_sim.log 2>&1 &
setsid ros2 launch robot2wd_bringup slam.launch.py > /tmp/make_map_slam.log 2>&1 &
python3 src/robot2wd_bringup/scripts/explore_and_save_map.py --out "$OUT"
echo "Đã lưu $OUT.yaml / $OUT.pgm"
