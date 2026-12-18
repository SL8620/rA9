#!/bin/bash
# P2 冒烟试验矩阵（并联踝电机力矩约束）：3 工况 × A/B 两组 × 1 次 = 6 run
#   A = 原控制器（ankleMotorConstraint.enabled 0，默认 task_.info）
#   B = 启用电机约束（matrix_freq/task_ambB.info，enabled 1）
# 工况：inplace 原地踏步 / v03 0.3 m/s 匀速 / push 0.1 m/s + 侧向 D2（6.2 N·s, 80 ms, 作用点躯干 CoM 上 0.3 m）
# 仅验证功能与初步求解表现，不做 30 次正式实验、不做 C 组。
# 用法: run_matrix_amb.sh [A|B|all]
set -u
RA9_DIR="$(cd "$(dirname "$0")/.." && pwd)"
WHAT="${1:-all}"
TASK_A="$RA9_DIR/src/humanoid_control/humanoid_interface/config/mpc/task_.info"
TASK_B="$RA9_DIR/matrix_freq/task_ambB.info"
[ -f "$TASK_B" ] || { echo "[amb] ERROR 缺 $TASK_B"; exit 1; }

run_group() {
  local grp="$1" task="$2"
  echo "[amb] === 组 $grp（$task） ==="
  TASK_FILE="$task" "$RA9_DIR/scripts/run_experiment.sh" "amb_inplace_${grp}_01" trot 0.0 20 15 \
    || echo "[amb] FAIL inplace_${grp}"
  sleep 5
  TASK_FILE="$task" "$RA9_DIR/scripts/run_experiment.sh" "amb_v03_${grp}_01" trot 0.3 20 15 \
    || echo "[amb] FAIL v03_${grp}"
  sleep 5
  TASK_FILE="$task" PUSH_DIR=lat PUSH_IMPULSE=6.2 PUSH_DURATION_MS=80 PUSH_R_Z=0.3 PUSH_DELAY_S=4 \
    "$RA9_DIR/scripts/run_experiment.sh" "amb_push_${grp}_01" trot 0.1 30 25 \
    || echo "[amb] FAIL push_${grp}"
  sleep 5
}

case "$WHAT" in
  A) run_group A "$TASK_A" ;;
  B) run_group B "$TASK_B" ;;
  all) run_group A "$TASK_A"; run_group B "$TASK_B" ;;
  *) echo "用法: run_matrix_amb.sh [A|B|all]"; exit 1 ;;
esac
echo "[amb] 完成（$WHAT）"
