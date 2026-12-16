#!/bin/bash
# 调频对照矩阵 P1 预跑：7 配置 × 3 工况 = 21 run（协议冻结版）
#
# 配置（MPC/WBC Hz）: M1=25/500 M2=50/500 B=100/500 M4=200/500 W1=100/100 W2=100/250 W4=1000（WBC）
# 工况:
#   A = 0.3 m/s 匀速行走（dur 20s / rec 15s，与 _2x 批 sim_base 同协议）
#   B = 0.1→0.3→0.1 m/s 变速（profile 8s/8s/8s，rec 28s）
#   C = 0.1 m/s 行走 + 侧向扰动 lat 6.2 N·s（中档，80ms，r_z 0.3；dur 30s / rec 25s，
#       与 _2x 批 sim_push_lat_L2_walk 同协议）
# 每格 1 次预跑（P1）；P2 每格补 _02/_03 配对重复。
#
# 用法: run_matrix_freq.sh [格子名...]  无参数 = 全部 21 格
set -u
RA9_DIR="$(cd "$(dirname "$0")/.." && pwd)"

CFGS="M1 M2 B M4 W1 W2 W4"
CONDS="A B C"

# 配置 -> MPC_HZ:WBC_HZ
cfg_freqs() {
  case "$1" in
    M1) echo "25:500" ;; M2) echo "50:500" ;; B) echo "100:500" ;;
    M4) echo "200:500" ;; W1) echo "100:100" ;; W2) echo "100:250" ;; W4) echo "100:1000" ;;
    *) echo "" ;;
  esac
}

run_cell() {
  local cfg="$1" cond="$2" rep="$3"
  local freqs; freqs=$(cfg_freqs "$cfg")
  [ -z "$freqs" ] && { echo "[matrix] ERROR 未知配置 $cfg"; return 1; }
  local mpc="${freqs%%:*}" wbc="${freqs##*:}"
  local name="sim_freq_${cfg}_${cond}_${rep}"

  local task_env=""
  if [ "$mpc" != "100" ]; then
    task_env="$RA9_DIR/matrix_freq/task_M${mpc}.info"
    [ -f "$task_env" ] || { echo "[matrix] ERROR 缺 task 变体 $task_env"; return 1; }
  fi

  echo "[matrix] === $name (MPC ${mpc} Hz / WBC ${wbc} Hz, cond $cond) ==="
  # 注意（2026-12-16 教训）：${var:+KEY=val} 展开出的 KEY=val 不被 bash 当赋值前缀，
  # 会被当命令名执行（"没有那个文件或目录"/"未找到命令"）。一律用 env 显式传环境变量。
  local envs=(env WBC_RATE_HZ="$wbc")
  [ -n "$task_env" ] && envs+=(TASK_FILE="$task_env")
  case "$cond" in
    A)
      "${envs[@]}" "$RA9_DIR/scripts/run_experiment.sh" "$name" trot 0.3 20 15
      ;;
    B)
      "${envs[@]}" CMD_VEL_MODE=profile CMD_VEL_PROFILE="0.1:8;0.3:8;0.1:8" \
        "$RA9_DIR/scripts/run_experiment.sh" "$name" trot 0.1 24 28
      ;;
    C)
      "${envs[@]}" PUSH_DIR=lat PUSH_IMPULSE=6.2 \
        "$RA9_DIR/scripts/run_experiment.sh" "$name" trot 0.1 30 25
      ;;
    *) echo "[matrix] ERROR 未知工况 $cond"; return 1 ;;
  esac
}

FAILED=""
REP="${REP:-01}"
if [ "$#" -gt 0 ]; then
  CELLS="$*"
else
  CELLS=""
  for cfg in $CFGS; do for cond in $CONDS; do CELLS="$CELLS ${cfg}_${cond}"; done; done
fi

for cell in $CELLS; do
  cfg="${cell%%_*}"; cond="${cell##*_}"
  if run_cell "$cfg" "$cond" "$REP"; then
    echo "[matrix] OK $cell"
  else
    echo "[matrix] FAIL $cell"
    FAILED="$FAILED $cell"
  fi
  sleep 5
done

echo "[matrix] 本轮完成。失败格:$FAILED"
[ -n "$FAILED" ] && exit 1
exit 0
