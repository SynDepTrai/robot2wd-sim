#!/usr/bin/env bash
# Chạy robot thật (real.launch.py) theo file cấu hình /etc/default/robot2wd. Dịch vụ systemd robot2wd gọi script này.
# Biến môi trường: ROBOT2WD_CONFIG (file cấu hình khác), ROBOT2WD_DRY_RUN=1 (chỉ in lệnh, không chạy).
set -eo pipefail
WS="$(cd "$(dirname "$0")/.." && pwd)"
CONFIG="${ROBOT2WD_CONFIG:-/etc/default/robot2wd}"
if [ -f "$CONFIG" ]; then set -a; source "$CONFIG"; set +a; fi
MODE="${MODE:-slam}"
HUSKYLENS="${HUSKYLENS:-false}"
SERIAL_PORT="${SERIAL_PORT:-/dev/robot2wd_pico}"
LIDAR_PORT="${LIDAR_PORT:-/dev/robot2wd_lidar}"

case "$MODE" in
  slam|nav) ;;
  *) echo "LỖI: MODE phải là slam hoặc nav (đang là '$MODE' trong $CONFIG)" >&2; exit 2 ;;
esac
if [ "$MODE" = nav ] && [ ! -f "${MAP:-}" ]; then
  echo "LỖI: MODE=nav cần MAP trỏ tới file map .yaml có thật (đang là '${MAP:-}' trong $CONFIG)" >&2
  exit 2
fi

ARGS=(robot2wd_bringup real.launch.py "mode:=$MODE" "serial_port:=$SERIAL_PORT" "lidar_port:=$LIDAR_PORT" "huskylens:=$HUSKYLENS")
[ "$MODE" = nav ] && ARGS+=("map:=$MAP")
if [ -n "${ROBOT2WD_DRY_RUN:-}" ]; then echo "ros2 launch ${ARGS[*]}"; exit 0; fi

source "$WS/scripts/env.sh"
exec ros2 launch "${ARGS[@]}"
