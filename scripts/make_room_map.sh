#!/usr/bin/env bash
# Tạo lại bản đồ phòng mô phỏng: sim + EKF + slam_toolbox, robot chạy một vòng rồi lưu src/robot2wd_bringup/maps/room.*
set -eo pipefail
cd "$(dirname "$0")/.."
source scripts/env.sh
OUT=src/robot2wd_bringup/maps/room
mkdir -p "$(dirname "$OUT")"
PIDS=()
# Mỗi launch chạy trong một nhóm tiến trình riêng (setsid) để dừng được cả các node con.
cleanup() {
  for p in "${PIDS[@]:-}"; do [ -n "$p" ] && kill -TERM -- "-$p" 2>/dev/null || true; done
  sleep 3
  for p in "${PIDS[@]:-}"; do [ -n "$p" ] && kill -KILL -- "-$p" 2>/dev/null || true; done  # node không thoát khi SIGTERM
  pkill -KILL -f "^gz sim .*robot2wd_bringup/worlds/" 2>/dev/null || true  # gz sim bỏ qua SIGTERM
}
trap cleanup EXIT
setsid ros2 launch robot2wd_bringup sim.launch.py headless:=true > /tmp/make_map_sim.log 2>&1 & PIDS+=($!)
setsid ros2 launch robot2wd_bringup slam.launch.py use_sim_time:=true > /tmp/make_map_slam.log 2>&1 & PIDS+=($!)
python3 src/robot2wd_bringup/scripts/explore_and_save_map.py --out "$OUT"
echo "Đã lưu $OUT.yaml / $OUT.pgm"
