#!/usr/bin/env bash
# Spike Task 0: Gazebo headless + gpu_lidar có ra dữ liệu /scan trong sandbox không GPU không.
# Exit 0 khi nhận được >=1 thông điệp /scan và có tia trúng hộp ở ~1.85 m.
set -uo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
export LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe
LOG="${TMPDIR:-/tmp}/gz_smoke.log"
gz sim -s -r --headless-rendering "$HERE/smoke/lidar_world.sdf" >"$LOG" 2>&1 &
GZ_PID=$!
trap 'kill $GZ_PID 2>/dev/null; sleep 2; kill -KILL $GZ_PID 2>/dev/null; pkill -KILL -f "^gz sim .*smoke/lidar_world.sdf" 2>/dev/null; wait $GZ_PID 2>/dev/null' EXIT  # gz sim bỏ qua SIGTERM
OUT="$(timeout 90 gz topic -e -t /scan -n 1 2>/dev/null || true)"
if [ -z "$OUT" ]; then echo "SMOKE_FAIL: không có dữ liệu /scan (log: $LOG)"; tail -n 15 "$LOG"; exit 1; fi
N=$(echo "$OUT" | grep -c '^ranges:' || true)
MIN=$(echo "$OUT" | awk '/^ranges:/{if(m==""||$2<m)m=$2} END{print m}')
echo "SMOKE_OK: ranges=$N min_range=$MIN"
awk -v m="$MIN" 'BEGIN{exit !(m>1.7 && m<2.0)}' || { echo "SMOKE_FAIL: min range ngoài kỳ vọng 1.7–2.0 m"; exit 1; }
