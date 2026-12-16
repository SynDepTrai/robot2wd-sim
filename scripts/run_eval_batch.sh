#!/usr/bin/env bash
# Chạy loạt thí nghiệm cho báo cáo đồ án rồi sinh docs/results/report.md (+ biểu đồ). Mất khoảng 1 giờ.
# Số lần chạy: N_UMB (mỗi chiều UMBmark), N_EKF (mỗi lần một chuỗi nhiễu khác: ODOM_SEED=1..N), N_NAV (số đích Nav2).
set -eo pipefail
cd "$(dirname "$0")/.."
N_UMB=${N_UMB:-5}; N_EKF=${N_EKF:-10}; N_NAV=${N_NAV:-20}
rm -rf results && mkdir -p results/ekf
bash scripts/run_eval.sh umbmark --side 1.5 --runs "$N_UMB" --out results/umbmark.csv
for s in $(seq 1 "$N_EKF"); do
  ODOM_SEED=$s bash scripts/run_eval.sh ekf --side 1.5 --out "results/ekf/seed_$s.csv"
done
bash scripts/run_eval.sh nav --n "$N_NAV" --seed 1 --out results/nav.csv
source scripts/env.sh && source install/setup.bash
ros2 run robot2wd_apps eval_report --results results --out docs/results
echo BATCH_DONE
