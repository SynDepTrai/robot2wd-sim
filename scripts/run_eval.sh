#!/usr/bin/env bash
# Chạy một thí nghiệm đánh giá trong sim và dọn dẹp tiến trình sau đó.
# Dùng: [ODOM_SEED=n] scripts/run_eval.sh umbmark|nav|ekf [tham số của script eval_*]
set -eo pipefail
cd "$(dirname "$0")/.."
source scripts/env.sh
WHAT="$1"; shift || true
PIDS=()
cleanup() {
  for p in "${PIDS[@]:-}"; do [ -n "$p" ] && kill -TERM -- "-$p" 2>/dev/null || true; done
  sleep 3
  for p in "${PIDS[@]:-}"; do [ -n "$p" ] && kill -KILL -- "-$p" 2>/dev/null || true; done  # node không thoát khi SIGTERM
  pkill -KILL -f "^gz sim .*robot2wd_bringup/worlds/" 2>/dev/null || true
}
trap cleanup EXIT
MAP=$(ros2 pkg prefix robot2wd_bringup)/share/robot2wd_bringup/maps/room.yaml
launch() { setsid ros2 launch "$@" > "/tmp/run_eval_$1_$2.log" 2>&1 & PIDS+=($!); }
case "$WHAT" in
  umbmark) launch robot2wd_bringup sim.launch.py headless:=true odom_ang_bias:=0.01 odom_seed:=${ODOM_SEED:-0}
           launch robot2wd_bringup ekf.launch.py use_sim_time:=true; sleep 15
           ros2 run robot2wd_apps eval_umbmark "$@" ;;
  nav)     launch robot2wd_bringup sim.launch.py headless:=true
           launch robot2wd_bringup nav.launch.py map:="$MAP" set_initial_pose:=true use_sim_time:=true; sleep 20
           ros2 run robot2wd_apps eval_nav "$@" ;;
  ekf)     launch robot2wd_bringup sim.launch.py headless:=true odom_ang_bias:=0.02 odom_seed:=${ODOM_SEED:-0}
           launch robot2wd_bringup ekf_compare.launch.py use_sim_time:=true; sleep 15
           ros2 run robot2wd_apps eval_ekf_compare "$@" ;;
  *) echo "Dùng: $0 umbmark|nav|ekf [tham số]"; exit 2 ;;
esac
