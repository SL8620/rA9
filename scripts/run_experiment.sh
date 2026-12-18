#!/bin/bash
# 一键自动化实验：启动闭环 → 使能输出 → 解除暂停 → 发步态/速度 → 录 rosbag → 收尾
# 用法: run_experiment.sh <实验名> [步态] [cmd_vx] [时长s] [录包秒数]
#   例: run_experiment.sh trot_vx03 trot 0.3 20 15
# 产物: experiments/<实验名>/{bag/, launch.log, params.txt}
set -u
NAME="${1:?用法: run_experiment.sh <实验名> [步态=trot] [cmd_vx=0.3] [时长s=20] [录包秒数=15]}"
GAIT="${2:-trot}"
CMD_VX="${3:-0.3}"
DURATION="${4:-20}"
REC_SECS="${5:-15}"

RA9_DIR="$(cd "$(dirname "$0")/.." && pwd)"
OUT="$RA9_DIR/experiments/$NAME"
# 防覆盖护栏（2026-10-09 教训：同名补录会让 rosbag 拒写而 params.txt 被新 run
# 覆盖 → bag 与 params 出处不一致，provenance 作废）。已有 bag 的目录一律拒绝。
if [ -e "$OUT/bag" ]; then
  echo "[run] ERROR: $OUT/bag 已存在，拒绝覆盖实验数据。换名重录（如 _05）或先归档。"
  exit 1
fi
mkdir -p "$OUT"

# 启动前清场（2026-10-10 教训）：上一 run 的僵尸 sim 若漏杀，会继续发布
# /sim_time 等话题，使本 run 的"解暂停验证"误放行 → 全程无步进数据。
# 与 EXIT trap 同款模式；本脚本一次只跑一个实验，独占合理。
pkill -9 -f "humanoid_mujoco_sim/humanoid_sim" 2>/dev/null
pkill -9 -f "cheat_controller_node" 2>/dev/null
pkill -9 -f "ros2 topic" 2>/dev/null   # timeout 杀父后 python 孙进程成孤儿，空转烧 CPU
pkill -9 -f "robot_state_publisher" 2>/dev/null  # 每 run 漏一个，累积拖慢 RTF
sleep 1

# ROS setup 脚本引用未绑定变量，与 set -u 不兼容，source 期间放开
set +u
source /opt/ros/jazzy/setup.bash
source "$RA9_DIR/install/setup.bash"
set -u

# 1) 启动闭环（仿真默认暂停、hwswitch 默认关 —— 都由本脚本控制）
#    launch 标志默认 teleop:=false rviz:=false render:=false（批量实验最优）。
#    允许用环境变量覆盖，用于排查自动化翻倒与手动成功的差异。
LAUNCH_TELEOP="${LAUNCH_TELEOP:-false}"
LAUNCH_RVIZ="${LAUNCH_RVIZ:-false}"
LAUNCH_RENDER="${LAUNCH_RENDER:-false}"
echo "[run] launch flags: teleop:=$LAUNCH_TELEOP rviz:=$LAUNCH_RVIZ render:=$LAUNCH_RENDER"
# TASK_FILE：MPC 配置变体（调频实验 M 组改 mpcDesiredFrequency）。默认 task_.info。
TASK_FILE="${TASK_FILE:-}"
TASK_ARG=""
if [ -n "$TASK_FILE" ]; then
  TASK_ARG="taskFile:=$TASK_FILE"
fi
ros2 launch humanoid_controllers load_cheat_controller.launch.py \
  teleop:=$LAUNCH_TELEOP rviz:=$LAUNCH_RVIZ render:=$LAUNCH_RENDER $TASK_ARG > "$OUT/launch.log" 2>&1 &
LAUNCH_PID=$!
trap 'kill $LAUNCH_PID 2>/dev/null; sleep 2; pkill -f "cheat_controller_node" 2>/dev/null; pkill -f "humanoid_mujoco_sim/humanoid_sim" 2>/dev/null; pkill -f "humanoid_target_trajectories_publisher" 2>/dev/null; pkill -f "humanoid_gait_command" 2>/dev/null; pkill -f "humanoid_mujoco_sim/teleop" 2>/dev/null; pkill -f rviz2 2>/dev/null; pkill -9 -f "ros2 topic" 2>/dev/null; pkill -9 -f "robot_state_publisher" 2>/dev/null; if [ -n "${BAG_PID:-}" ]; then kill -TERM $BAG_PID 2>/dev/null; for i in $(seq 1 60); do kill -0 $BAG_PID 2>/dev/null || break; sleep 1; done; kill -9 $BAG_PID 2>/dev/null; fi' EXIT

# 2) 等控制器就绪（MPC 观测流出现 = 初始策略已收到）
echo "[run] waiting for controller..."
for i in $(seq 1 60); do
  if timeout --kill-after=2 10 ros2 topic echo /humanoid_mpc_observation --once >/dev/null 2>&1; then
    echo "[run] controller ready (${i}s)"; break
  fi
  [ "$i" = 60 ] && { echo "[run] ERROR: controller never came up"; exit 1; }
  sleep 1
done

# 2.4) 录包从使能/解暂停之前就开始 —— 早期版本在动作后 3s 才录，
#    反复错过跌倒关键窗口（解暂停后 1.5-3s 内发散），无法归因。
ros2 bag record -o "$OUT/bag" \
  /humanoid_mpc_observation /humanoid_mpc_mode_schedule /humanoid_gait_mode_schedule \
  /humanoid/optimizedStateTrajectory /humanoid/desiredBaseTrajectory \
  /humanoid/desiredFeetTrajectory/LTOE /humanoid/desiredFeetTrajectory/RTOE \
  /humanoid/desiredFeetTrajectory/LHEEL /humanoid/desiredFeetTrajectory/RHEEL \
  /ground_truth/state /jointsPosVel /imu /pauseFlag /simContactFlag /cmd_contactFlag \
  /targetTorque /targetPos /targetVel /targetKp /targetKd /realTorque /controlInput /foot_vel_estimate /contactForce \
  /mpc_solve_time_ms /wbc_solve_time_ms /wbc_qp_status /wbc_ankle_status /wbc_abort /torque_chain /cmd_vel /hwswitch /pauseCmd /sim_time /sim_push_fired \
  > "$OUT/bag_record.log" 2>&1 &
BAG_PID=$!

# 2.5) 杀掉本栈的 teleop（实验用 /cmd_vel 直发，teleop 的 150Hz 广播必须消失）
pkill -9 -f "humanoid_mujoco_sim/teleop" 2>/dev/null
sleep 0.5

# 3) 使能输出（否则力矩/目标指令被 hwSwitch 门控不发）。
#    注意 DDS 发现竞态：--once 单发可能赶在订阅端发现前丢失，
#    关键命令一律重复发布数秒（run_experiment 早期版本 3 连发全部丢失）。
ros2 topic pub -r 2 /hwswitch std_msgs/msg/Bool "data: true" >/dev/null 2>&1 &
HWSW_PID=$!
# 使能确认（关键，2026-10-09）：/hwswitch 发出 ≠ 控制器收到。实测 rtf_smoke_001
# 中控制器的订阅晚 ~2.5s 才建立（DDS 发现竞态），解暂停瞬间 /targetTorque 尚未
# 流出 → sim 侧 targetKp/targetTorque 缓存为 0 → 无力矩自由落体，0.5s 内倒地。
# manual_repro_003 走通正是因为人工提前 3 分钟使能、力矩早已在流。
# 故此处不盲等，改为确认 /targetTorque 真的在流（hwSwitch_ 门控已生效）再继续。
echo "[run] waiting for enable to take effect (/targetTorque streaming)..."
ENABLED=0
for i in $(seq 1 60); do
  if timeout --kill-after=2 10 ros2 topic echo /targetTorque --once >/dev/null 2>&1; then
    ENABLED=1; echo "[run] enable confirmed after ${i} checks"; break
  fi
done
if [ "$ENABLED" != "1" ]; then
  echo "[run] ERROR: 使能 120s 内未生效（/targetTorque 未流出），中止（否则必翻）"
  exit 1
fi
# 使能→解暂停的等待：仿真暂停时控制器仍以 500Hz 跑、MPC 在冻结时刻反复求解。
PRE_UNPAUSE_WAIT="${PRE_UNPAUSE_WAIT:-2}"

# 3.5) 解暂停前"喂"零速指令，把 MPC 参考重锚到标准站立参考（关键，2026-10-09）。
#    cmdVelToTargetTrajectories（TargetTrajectoriesPublisher.cpp）会把参考设为
#    (r_c 速度=cmd, 基座高度=comHeight 0.952, 关节=defaultJointState)；若参考只有
#    starting() 的"保持冻结状态"，MPC 会收敛到 sum|τ_ff|≈42 Nm 的弱解（撑不住
#    62 kg），解暂停即坠。manual_repro_003 走通正因 teleop 零速广播重锚过参考
#    （实测其 τ_ff 全程 190~207 Nm 的站立支撑解）。等待 45s 无效——解是稳定的，
#    不是收敛时间问题。
timeout --kill-after=2 8 ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}" >/dev/null 2>&1
sleep "$PRE_UNPAUSE_WAIT"

# 4) 解除仿真暂停（替代手动按 SPACE）——必须**验证**，不能盲发（2026-10-09）。
#    /pauseCmd 同样有 DDS 发现竞态：timeout 3 单次发布可能整批丢失 → sim 永不解暂停
#    （指纹：/realTorque /simContactFlag /sim_time 全 0 条，而 /imu /ground_truth
#    在暂停分支 9kHz 刷屏）。v03_01/v03_05/rtf_prof_001 即此死因。
echo "[run] unpausing (verified via /sim_time)..."
UNPAUSED=0
for i in $(seq 1 30); do
  timeout --kill-after=2 8 ros2 topic pub -r 5 /pauseCmd std_msgs/msg/Bool "data: false" >/dev/null 2>&1
  if timeout --kill-after=2 10 ros2 topic echo /sim_time --once >/dev/null 2>&1; then
    UNPAUSED=1; echo "[run] sim unpaused (attempt $i)"; break
  fi
done
if [ "$UNPAUSED" != "1" ]; then
  echo "[run] ERROR: 解暂停 60s 未生效（/sim_time 未流出），中止（否则整 run 无步进数据）"
  exit 1
fi

# 5) 发步态（ModeSchedule 与 gait 字符串双通道，复刻键盘节点行为；
#    模板值取自 humanoid_interface/config/command/gait_.info，模式编码 LCONTACT=1 RCONTACT=2 STANCE=3）
case "$GAIT" in
  stance)      SEQ="[3]";                TIMES="[0.0, 1000.0]" ;;
  trot)        SEQ="[1, 2]";             TIMES="[0.0, 0.45, 0.9]" ;;
  walk)        SEQ="[1, 3, 2, 3]";       TIMES="[0.0, 0.45, 0.6, 1.05, 1.2]" ;;
  quick_trot)  SEQ="[1, 2]";             TIMES="[0.0, 0.3, 0.6]" ;;
  *) echo "[run] ERROR: 未知步态 '$GAIT'（可选 stance/trot/walk/quick_trot）"; exit 1 ;;
esac
timeout --kill-after=2 8 ros2 topic pub -r 2 /humanoid_gait_mode_schedule std_msgs/msg/String "{data: '$GAIT'}" >/dev/null 2>&1
timeout --kill-after=2 8 ros2 topic pub -r 2 /humanoid_mpc_mode_schedule ocs2_msgs/msg/ModeSchedule "{event_times: $TIMES, mode_sequence: $SEQ}" >/dev/null 2>&1
echo "[run] gait=$GAIT"

# 6) 发速度指令。
#    /cmd_vel 单位就是 m/s，TargetTrajectoriesPublisher 直接把它当目标速度
#    （cmdVel[0]=msg->linear.x，无缩放；reference_.info 的 0.7 只用于位姿目标路径）。
#    CMD_VEL_MODE 控制发送方式（默认 continuous，保持历史行为）：
#      continuous - 全程 -r 20 连续发
#      burst      - 只发 2 s 就停（用于验证「连续覆盖参考」是否为翻倒根因）
#      none       - 完全不发
CMD_VEL_MODE="${CMD_VEL_MODE:-continuous}"
CMDVEL_PID=""
case "$CMD_VEL_MODE" in
  continuous) CMD_VEL_DUR="$DURATION" ;;
  burst)      CMD_VEL_DUR=2 ;;
  none)       CMD_VEL_DUR=0 ;;
  profile)    CMD_VEL_DUR=0 ;;   # 段序列见下，由 CMD_VEL_PROFILE 定义
  *) echo "[run] ERROR: 未知 CMD_VEL_MODE '$CMD_VEL_MODE'（continuous/burst/none/profile）"; exit 1 ;;
esac
if [ "$CMD_VEL_DUR" -gt 0 ]; then
  ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: $CMD_VX, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}" >/dev/null 2>&1 &
  CMDVEL_PID=$!
  if [ "$CMD_VEL_MODE" = "burst" ]; then
    ( sleep "$CMD_VEL_DUR"; kill "$CMDVEL_PID" 2>/dev/null ) &
  fi
fi
# profile 模式（变速工况 B）：CMD_VEL_PROFILE="v:dur;v:dur;..." 段序列依次发布
#   例 0.1:8;0.3:8;0.1:8 = 0.1 m/s 走 8s → 0.3 m/s 8s → 0.1 m/s 8s
if [ "$CMD_VEL_MODE" = "profile" ]; then
  : "${CMD_VEL_PROFILE:?profile 模式需要 CMD_VEL_PROFILE='v:dur;v:dur;...'}"
  (
    for seg in ${CMD_VEL_PROFILE//;/ }; do
      V="${seg%%:*}"; D="${seg##*:}"
      timeout --kill-after=2 "$D" ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: $V, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}" >/dev/null 2>&1
    done
  ) &
  CMDVEL_PID=$!
fi
echo "[run] cmd_vx=$CMD_VX mode=$CMD_VEL_MODE for ${DURATION}s"

# 6.5) 扰动注入（可选，C6 交付需求 A2）。PUSH_DIR=lat|fwd PUSH_IMPULSE=N·s
#    力幅 = 冲量/时长；作用点高于躯干 CoM（PUSH_R_Z，默认 0.3m）以力矩补偿
#    M = r×F 表达：lat → F=(0,Fy,0), M=(−Rz·Fy,0,0)；fwd → F=(Fx,0,0), M=(0,Rz·Fx,0)。
#    消息带 trigger_sim_time（当前 /sim_time + PUSH_DELAY_S），可重复发布而只
#    生效一次（对抗 DDS 发现竞态又不重复施力）。
PUSH_STATUS="none"
if [ -n "${PUSH_IMPULSE:-}" ]; then
  PUSH_DIR="${PUSH_DIR:-lat}"
  PUSH_DURATION_MS="${PUSH_DURATION_MS:-80}"
  PUSH_R_Z="${PUSH_R_Z:-0.3}"
  PUSH_DELAY_S="${PUSH_DELAY_S:-5}"
  F_MAG=$(awk "BEGIN{printf \"%.3f\", $PUSH_IMPULSE / ($PUSH_DURATION_MS/1000.0)}")
  if [ "$PUSH_DIR" = "lat" ]; then
    FX=0.0; FY=$F_MAG; FZ=0.0
    MX=$(awk "BEGIN{printf \"%.3f\", -$PUSH_R_Z * $F_MAG}"); MY=0.0; MZ=0.0
  else
    FX=$F_MAG; FY=0.0; FZ=0.0
    MX=0.0; MY=$(awk "BEGIN{printf \"%.3f\", $PUSH_R_Z * $F_MAG}"); MZ=0.0
  fi
  # 触发=−1 即收即发：timing 不靠发布端猜（ros2 echo/pub 各自都要 ~4s DDS 发现，
  # timeout 短了必挂——2026-10-09 教训：trigger 兜底 3.0 + pub 未连上 → 推力未送达）。
  # 实际施力时刻由 sim 发 /sim_push_fired 回执，analyze_push 以回执为准。
  TRIG=-1
  echo "[run] push: dir=$PUSH_DIR impulse=$PUSH_IMPULSE N·s F=$F_MAG N dur=${PUSH_DURATION_MS}ms trigger=immediate"
  timeout --kill-after=2 15 ros2 topic pub -r 10 /sim_push std_msgs/msg/Float32MultiArray \
    "{data: [$FX, $FY, $FZ, $MX, $MY, $MZ, $PUSH_DURATION_MS, $TRIG]}" >/dev/null 2>&1 &
  PUSH_PUB_PID=$!
  PUSH_STATUS="dir=$PUSH_DIR impulse=$PUSH_IMPULSE N.s duration_ms=$PUSH_DURATION_MS r_z=$PUSH_R_Z trigger=immediate force_N=$F_MAG"
fi

# 7) 保持实验窗口（录包已在 2.4 启动）
sleep "$REC_SECS"
# 收尾必须等录包进程写完 metadata.yaml 否则 bag 读不了。
# 注意：非交互 shell 的后台任务 SIGINT 被忽略（POSIX），必须用 SIGTERM。
kill -TERM $BAG_PID 2>/dev/null
for i in $(seq 1 60); do
  kill -0 $BAG_PID 2>/dev/null || break
  sleep 1
done
kill -9 $BAG_PID 2>/dev/null
[ -n "$CMDVEL_PID" ] && kill $CMDVEL_PID 2>/dev/null
[ -n "${PUSH_PUB_PID:-}" ] && kill $PUSH_PUB_PID 2>/dev/null

# 8) 收尾：停输出、恢复暂停（先杀持续使能的发布者再关）
kill $HWSW_PID 2>/dev/null
timeout --kill-after=2 8 ros2 topic pub -r 2 /hwswitch std_msgs/msg/Bool "data: false" >/dev/null 2>&1
timeout --kill-after=2 8 ros2 topic pub -r 2 /pauseCmd std_msgs/msg/Bool "data: true" >/dev/null 2>&1

# 9) 记录实验参数（可溯源）
cat > "$OUT/params.txt" <<EOF
name=$NAME
gait=$GAIT
cmd_vx=$CMD_VX
cmd_vel_mode=$CMD_VEL_MODE
cmd_vel_profile=${CMD_VEL_PROFILE:-}
pre_unpause_wait_s=$PRE_UNPAUSE_WAIT
launch_teleop=$LAUNCH_TELEOP
launch_rviz=$LAUNCH_RVIZ
launch_render=$LAUNCH_RENDER
duration_s=$DURATION
record_s=$REC_SECS
push_mode=${PUSH_IMPULSE:+force}
push_dir=${PUSH_DIR:-}
push_impulse=${PUSH_IMPULSE:-}
push_duration_ms=${PUSH_DURATION_MS:-}
push_body=${PUSH_IMPULSE:+base_link}
push_r_z=${PUSH_R_Z:-}
push_time_sim_trigger=${PUSH_IMPULSE:+immediate}
push_spec=$PUSH_STATUS
date=$(date -Iseconds)
git_commit=$(git -C "$RA9_DIR" rev-parse HEAD)
git_dirty=$(git -C "$RA9_DIR" status --porcelain | wc -l)
mjcxml_path=${MJCXML_PATH:-"(default) humanoid_legged_control_.xml"}
task_info_sha=$(sha256sum "$RA9_DIR/src/humanoid_control/humanoid_interface/config/mpc/task_.info" | cut -c1-12)
task_file_used=${TASK_FILE:-"(default) install/.../config/mpc/task_.info"}
task_file_sha=$(sha256sum "${TASK_FILE:-$RA9_DIR/install/humanoid_interface/share/humanoid_interface/config/mpc/task_.info}" 2>/dev/null | cut -c1-12)
mpc_hz=$(grep -E 'mpcDesiredFrequency' "${TASK_FILE:-$RA9_DIR/install/humanoid_interface/share/humanoid_interface/config/mpc/task_.info}" 2>/dev/null | head -1 | grep -oE '[0-9]+' | head -1)
wbc_hz=${WBC_RATE_HZ:-500}
wbc_delay_ms=${WBC_DELAY_MS:-0}
mpc_delay_ms=${MPC_DELAY_MS:-0}
mpc_hold_period_ms=${MPC_HOLD_PERIOD_MS:-0}
wbc_hold_on_overrun=${WBC_HOLD_ON_OVERRUN:-0}
wbc_budget_ms=${WBC_BUDGET_MS:-2.0}
nuc_envelope=${NUC_ENVELOPE:-none}
nuc_cpus=${NUC_CPUS:-}
nuc_cpu_max=${NUC_CPU_MAX:-}
nuc_load_threads=${NUC_LOAD_THREADS:-0}
mjcf_sha=$(sha256sum "${MJCXML_PATH:-$RA9_DIR/install/humanoid_legged_description/share/humanoid_legged_description/mjcf/humanoid_legged_control_.xml}" 2>/dev/null | cut -c1-12)
torque_limits_task=$(python3 -c "
import re
t=open('$RA9_DIR/src/humanoid_control/humanoid_interface/config/mpc/task_.info',encoding='utf-8').read()
b=re.search(r'torqueLimitsTask\s*\{(.*?)\}',t,re.S).group(1)
d={int(i):float(v) for i,v in re.findall(r'\(\s*(\d)\s*,\s*0\s*\)\s+([\d.]+)',b)}
print('/'.join('%.0f'%d[i] for i in range(6)))
" 2>/dev/null)
torque_limits_src=[实测]task_.info torqueLimitsTask
actuator_model=ideal_torque_source（仿真无执行器动力学；非理想性由 make_synth_real.py 后处理叠加，见 NOTE.md §13）
EOF
echo "[run] done -> $OUT"
grep -A4 "Benchmarking" "$OUT/launch.log" | tail -8
