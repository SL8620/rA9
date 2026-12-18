#!/bin/bash
# P3 冒烟矩阵（并联踝电机约束 A/B/C 对照）：3 工况 × 3 组 = 9 run
#   A = 原控制器（ankleMotorConstraint.enabled 0）          task_.info
#   B = 前馈约束（enabled 1, useFeedbackInQp 0）            matrix_freq/task_ambB.info
#   C = 反馈感知约束（enabled 1, useFeedbackInQp 1）        matrix_freq/task_ambC.info
# 工况：inplace 原地踏步 / v03 0.3 m/s 匀速 / push 0.1 m/s + 侧向 D2（6.2 N·s, 80 ms, 作用点躯干 CoM 上 0.3 m）
# 统一日志字段（/torque_chain 同步链 + /wbc_qp_status + /wbc_ankle_status）、统一采样与施力相位（PUSH_DELAY_S=4）。
# 仅冒烟对照，不启动正式实验矩阵。
# 用法: run_matrix_p3.sh [A|B|C|all]
set -u
RA9_DIR="$(cd "$(dirname "$0")/.." && pwd)"
WHAT="${1:-all}"
TASK_A="$RA9_DIR/src/humanoid_control/humanoid_interface/config/mpc/task_.info"
TASK_B="$RA9_DIR/matrix_freq/task_ambB.info"
TASK_C="$RA9_DIR/matrix_freq/task_ambC.info"
for f in "$TASK_B" "$TASK_C"; do [ -f "$f" ] || { echo "[p3] ERROR 缺 $f"; exit 1; }; done

run_group() {
  local grp="$1" task="$2"
  echo "[p3] === 组 $grp（$task） ==="
  TASK_FILE="$task" "$RA9_DIR/scripts/run_experiment.sh" "p3_inplace_${grp}_01" trot 0.0 20 15 \
    || echo "[p3] FAIL inplace_${grp}"
  sleep 5
  TASK_FILE="$task" "$RA9_DIR/scripts/run_experiment.sh" "p3_v03_${grp}_01" trot 0.3 20 15 \
    || echo "[p3] FAIL v03_${grp}"
  sleep 5
  TASK_FILE="$task" PUSH_DIR=lat PUSH_IMPULSE=6.2 PUSH_DURATION_MS=80 PUSH_R_Z=0.3 PUSH_DELAY_S=4 \
    "$RA9_DIR/scripts/run_experiment.sh" "p3_push_${grp}_01" trot 0.1 30 25 \
    || echo "[p3] FAIL push_${grp}"
  sleep 5
}

case "$WHAT" in
  A) run_group A "$TASK_A" ;;
  B) run_group B "$TASK_B" ;;
  C) run_group C "$TASK_C" ;;
  all) run_group A "$TASK_A"; run_group B "$TASK_B"; run_group C "$TASK_C" ;;
  *) echo "用法: run_matrix_p3.sh [A|B|C|all]"; exit 1 ;;
esac
echo "[p3] 完成（$WHAT）"
