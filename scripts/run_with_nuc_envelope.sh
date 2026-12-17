#!/bin/bash
# NUC 算力包络：把实验链（仿真+控制+录包）限制在 NUC 14 Pro (Core Ultra 7 155H)
# 量级的算力环境下跑，用以估计调频配置在实机 NUC 上的计算余量。
#
# ⚠️ 口径（必须随结果一起写）：这是"算力包络仿真"，不是实机证据——
#    微架构 IPC/缓存差异、大小核调度、散热降频、EtherCAT/IO 延迟均未建模。
#    包络以 real/ 42 run 的实机 NUC 实测求解耗时为标定锚点
#    （MPC 2.72–2.85 ms、WBC 0.195–0.221 ms，100/500 配置）。
#
# 手段（无 root 可用）：
#   1. taskset 钉核（默认 6 物理核 ≈ 155H 的 6 个 P 核）
#   2. 用户 cgroup cpu.max 配额（默认 450% ≈ 155H 持续 4 线程满载预算）
#   3. 同核竞争线程（模拟机载其它进程：录包/通信/上层）
#
# 预设（NUC_ENVELOPE）：
#   none  不限制（对照）
#   E1    钉核 + 2 竞争线程（竞争为主）
#   E2    钉核 + 2 竞争线程 + cpu.max 450%（竞争+持续预算）
# 可用 NUC_CPUS / NUC_CPU_MAX / NUC_LOAD_THREADS 覆盖。
#
# 用法: NUC_ENVELOPE=E2 ./scripts/run_with_nuc_envelope.sh <run_experiment 参数...>
set -u
PRESET="${NUC_ENVELOPE:-E2}"
CG_BASE="/sys/fs/cgroup/user.slice/user-$(id -u).slice/user@$(id -u).service"
CG="$CG_BASE/nuc_env"

case "$PRESET" in
  none) NUC_CPUS="${NUC_CPUS:-}";     NUC_CPU_MAX="${NUC_CPU_MAX:-}";        NUC_LOAD_THREADS="${NUC_LOAD_THREADS:-0}" ;;
  E1)   NUC_CPUS="${NUC_CPUS:-0-5}";  NUC_CPU_MAX="${NUC_CPU_MAX:-}";        NUC_LOAD_THREADS="${NUC_LOAD_THREADS:-2}" ;;
  E2)   NUC_CPUS="${NUC_CPUS:-0-5}";  NUC_CPU_MAX="${NUC_CPU_MAX:-45000 100000}"; NUC_LOAD_THREADS="${NUC_LOAD_THREADS:-2}" ;;
  *) echo "[nuc] ERROR 未知预设 $PRESET"; exit 1 ;;
esac
export NUC_ENVELOPE="$PRESET" NUC_CPUS NUC_CPU_MAX NUC_LOAD_THREADS   # 子进程 params.txt 溯源用

LOAD_PIDS=""
cleanup() {
  for p in $LOAD_PIDS; do kill "$p" 2>/dev/null; done
  # 退出 cgroup 后删组（留着会累积）
  echo $$ > "$CG_BASE/cgroup.procs" 2>/dev/null
  rmdir "$CG" 2>/dev/null
}
trap cleanup EXIT

# 1) cgroup 配额
if [ -n "$NUC_CPU_MAX" ]; then
  mkdir -p "$CG" 2>/dev/null
  if [ -d "$CG" ]; then
    echo "$NUC_CPU_MAX" > "$CG/cpu.max" 2>/dev/null && echo "[nuc] cpu.max=$NUC_CPU_MAX"
    echo $$ > "$CG/cgroup.procs" 2>/dev/null
  else
    echo "[nuc] WARN cgroup 不可用，跳过配额"
  fi
fi

# 2) 钉核（本进程及所有子进程继承）
if [ -n "$NUC_CPUS" ]; then
  taskset -c "$NUC_CPUS" -p $$ >/dev/null 2>&1
  echo "[nuc] taskset -c $NUC_CPUS"
fi

# 3) 竞争线程（同核忙等，模拟机载其它进程）
for i in $(seq 1 "$NUC_LOAD_THREADS"); do
  python3 -c "
import hashlib
while True:
    hashlib.sha256(b'x' * 4096).digest()
" &
  LOAD_PIDS="$LOAD_PIDS $!"
done
[ "$NUC_LOAD_THREADS" -gt 0 ] && echo "[nuc] 竞争线程 x$NUC_LOAD_THREADS"

echo "[nuc] 预设=$PRESET 启动实验: $*"
"$@"
rc=$?
echo "[nuc] 实验退出码 $rc"
exit $rc
