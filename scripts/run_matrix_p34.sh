#!/bin/bash
# P3 长窗 + P4 三任务消融（计划书 P19"长时间重复行走"、r14"消融对照组"）
#
# P3 长窗（60 s 录制，改善稳态窗与窗口敏感性）：
#   LW_A = 0.3 m/s 匀速（dur 70 / rec 60）× 3
#   LW_E = 0.1 m/s 匀速（dur 70 / rec 60）× 3
# P4 三任务消融（基准 100/500，weight 逐项置零；**不碰支撑脚约束口径**）：
#   NS = weight.swingLeg 0（去摆动脚任务）
#   NB = weight.baseAccel 0（去基座加速度任务）
#   NC = weight.contactForce 0（去接触力任务）
#   工况 A（0.3 匀速 20/15）+ C（0.1 + lat 6.2 N·s 30/25）× 3 重复 = 18 run
#
# 用法: run_matrix_p34.sh [p3|p4|all]
set -u
RA9_DIR="$(cd "$(dirname "$0")/.." && pwd)"
WHAT="${1:-all}"

run_p3() {
  for rep in 01 02 03; do
    echo "[p34] === sim_freq_LW_A_${rep} (0.3 m/s, 60s rec) ==="
    "$RA9_DIR/scripts/run_experiment.sh" "sim_freq_LW_A_${rep}" trot 0.3 70 60 || echo "[p34] FAIL LW_A_${rep}"
    sleep 5
    echo "[p34] === sim_freq_LW_E_${rep} (0.1 m/s, 60s rec) ==="
    "$RA9_DIR/scripts/run_experiment.sh" "sim_freq_LW_E_${rep}" trot 0.1 70 60 || echo "[p34] FAIL LW_E_${rep}"
    sleep 5
  done
}

run_p4() {
  for grp in NS NB NC; do
    task="$RA9_DIR/matrix_freq/task_ABL${grp}.info"
    [ -f "$task" ] || { echo "[p34] ERROR 缺 $task"; continue; }
    for rep in 01 02 03; do
      echo "[p34] === sim_freq_${grp}_A_${rep} (task_ABL${grp}, cond A) ==="
      TASK_FILE="$task" "$RA9_DIR/scripts/run_experiment.sh" "sim_freq_${grp}_A_${rep}" trot 0.3 20 15 \
        || echo "[p34] FAIL ${grp}_A_${rep}"
      sleep 5
      echo "[p34] === sim_freq_${grp}_C_${rep} (task_ABL${grp}, cond C) ==="
      TASK_FILE="$task" PUSH_DIR=lat PUSH_IMPULSE=6.2 \
        "$RA9_DIR/scripts/run_experiment.sh" "sim_freq_${grp}_C_${rep}" trot 0.1 30 25 \
        || echo "[p34] FAIL ${grp}_C_${rep}"
      sleep 5
    done
  done
}

case "$WHAT" in
  p3) run_p3 ;;
  p4) run_p4 ;;
  all) run_p3; run_p4 ;;
  *) echo "用法: run_matrix_p34.sh [p3|p4|all]"; exit 1 ;;
esac
echo "[p34] 完成（$WHAT）"
