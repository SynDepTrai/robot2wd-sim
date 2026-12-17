#!/usr/bin/env bash
# Cài dịch vụ systemd robot2wd để Pi tự chạy robot khi bật nguồn (chạy trên Pi, sau scripts/setup_robot.sh).
#   bash scripts/install_autostart.sh          cài và bật (khởi động cùng Pi từ lần bật sau)
#   bash scripts/install_autostart.sh --now    cài, bật và chạy ngay
#   bash scripts/install_autostart.sh --uninstall
#   --root DIR: ghi vào DIR thay cho / (để thử, không gọi systemctl)
set -eo pipefail
WS="$(cd "$(dirname "$0")/.." && pwd)"
ROOT=""; NOW=""; UNINSTALL=""
while [ $# -gt 0 ]; do
  case "$1" in
    --root) ROOT="$2"; shift ;;
    --now) NOW=1 ;;
    --uninstall) UNINSTALL=1 ;;
    *) echo "Tham số không hợp lệ: $1" >&2; exit 2 ;;
  esac
  shift
done
SUDO=""; [ -z "$ROOT" ] && [ "$(id -u)" -ne 0 ] && SUDO="sudo"
UNIT="$ROOT/etc/systemd/system/robot2wd.service"
CONFIG="$ROOT/etc/default/robot2wd"
RUN_USER="${SUDO_USER:-$(id -un)}"
systemctl_() { [ -z "$ROOT" ] && $SUDO systemctl "$@" || true; }

if [ -n "$UNINSTALL" ]; then
  systemctl_ disable --now robot2wd.service
  $SUDO rm -f "$UNIT"
  systemctl_ daemon-reload
  echo "Đã gỡ dịch vụ robot2wd (giữ lại $CONFIG)"
  exit 0
fi

$SUDO mkdir -p "$(dirname "$UNIT")" "$(dirname "$CONFIG")"
$SUDO tee "$UNIT" >/dev/null <<UNIT_EOF
[Unit]
Description=robot2wd: micro-ROS, RPLIDAR, SLAM/Nav2 (real.launch.py)
After=network-online.target
Wants=network-online.target

[Service]
Type=simple
User=$RUN_USER
ExecStart=$WS/scripts/start_robot.sh
Restart=on-failure
RestartSec=5
KillSignal=SIGINT
TimeoutStopSec=30

[Install]
WantedBy=multi-user.target
UNIT_EOF
if [ -f "$CONFIG" ]; then
  echo "Giữ nguyên cấu hình đã có: $CONFIG"
else
  $SUDO install -m 644 "$WS/scripts/robot2wd.default" "$CONFIG"
  echo "Đã tạo cấu hình mặc định: $CONFIG (MODE=slam)"
fi
systemctl_ daemon-reload
systemctl_ enable robot2wd.service
[ -n "$NOW" ] && systemctl_ restart robot2wd.service
echo "Đã cài dịch vụ robot2wd cho user $RUN_USER. Xem log: journalctl -u robot2wd -f"
