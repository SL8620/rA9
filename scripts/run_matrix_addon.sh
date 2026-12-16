#!/bin/bash
# 附加仿真：延迟注入与超时保持对照（计划书 §三.3"条件允许时增加延迟及超时保持对照"）
# ⚠️ 明确为附加仿真，与 7×3 调频主矩阵分开解释，不并入主对照表结论。
#
# 组别（均在基准 100/500 配置上叠加）：
#   L1 = WBC_DELAY_MS=2            执行环每周期 +2 ms 延迟（周期 40%）
#   L2 = MPC_DELAY_MS=10           策略延迟 +10 ms（= 一个 MPC 周期）
#   T1 = MPC_HOLD_PERIOD_MS=25     策略刷新按住到 25 ms（求解超时后保持旧解的代理）
#   T2 = WBC_HOLD_ON_OVERRUN=1 + WBC_BUDGET_MS=0.1
#                                  求解超 0.1 ms 即沿用上周期指令（超时保持）
# 工况：A = 0.3 m/s 匀速（20/15s）；C = 0.1 m/s + lat 6.2 N·s（30/25s）
# 每组每工况 3 重复（REP=01..03）。
#
# 用法: run_matrix_addon.sh [组名...]  无参数 = 全部 4 组 × 2 工况
set -u
RA9_DIR="$(cd "$(dirname "$0")/.." && pwd)"
CONDS="A C"
GRP_LIST="L1 L2 T1 T2"

group_env() {
  case "$1" in
    L1) echo "WBC_DELAY_MS=2" ;;
    L2) echo "MPC_DELAY_MS=10" ;;
    T1) echo "MPC_HOLD_PERIOD_MS=25" ;;
    T2) echo "WBC_HOLD_ON_OVERRUN=1 WBC_BUDGET_MS=0.1" ;;
    *) echo "" ;;
  esac
}

# 工况 A = 0.3 m/s 匀速；工况 C = 0.1 m/s + 侧向扰动（PUSH_* 用 env 一并传入）
run_a() {
  local grp="$1" rep="$2"
  local name="sim_freq_${grp}_A_${rep}"
  local envstr; envstr=$(group_env "$grp")
  echo "[addon] === $name ($envstr, cond A) ==="
  # shellcheck disable=SC2086
  env $envstr "$RA9_DIR/scripts/run_experiment.sh" "$name" trot 0.3 20 15
}

run_c() {
  local grp="$1" rep="$2"
  local name="sim_freq_${grp}_C_${rep}"
  local envstr; envstr=$(group_env "$grp")
  echo "[addon] === $name ($envstr, cond C) ==="
  # shellcheck disable=SC2086
  env $envstr PUSH_DIR=lat PUSH_IMPULSE=6.2 \
      "$RA9_DIR/scripts/run_experiment.sh" "$name" trot 0.1 30 25
}

REP="${REP:-01}"
FAILED=""
for grp in $GRP_LIST; do
  case " $* " in *" $grp "*) ;; *) [ "$#" -gt 0 ] && continue ;; esac
  if run_a "$grp" "$REP"; then
    echo "[addon] OK ${grp}_A"
  else
    echo "[addon] FAIL ${grp}_A"; FAILED="$FAILED ${grp}_A"
  fi
  sleep 5
  if run_c "$grp" "$REP"; then
    echo "[addon] OK ${grp}_C"
  else
    echo "[addon] FAIL ${grp}_C"; FAILED="$FAILED ${grp}_C"
  fi
  sleep 5
done
echo "[addon] 本轮完成（REP=$REP）。失败格:$FAILED"
[ -n "$FAILED" ] && exit 1
exit 0
