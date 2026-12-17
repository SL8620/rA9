#!/usr/bin/env python3
"""调频矩阵补算：足端 RMSE、统一采样尺度力矩变化率、工况 B 过渡指标。

对 experiments/sim_freq_* 每 run 计算：
1. 足端 RMSE：/ground_truth/state + /jointsPosVel → MuJoCo 正解得 4 足端点
   （l/r_foot_toe/heel）世界坐标，对 /humanoid/desiredFeetTrajectory/<点> 的
   规划位置做时间最近邻配对；窗口 = analysis/summary.txt 的 steady window
   （缺失则用解暂停后的全程）。
2. 力矩变化率：/targetTorque 统一重采样到 100 Hz 网格后算 |dτ/dt|，
   报 RMS / P95 / max（跨 12 关节合并）。
3. 工况 B 过渡指标（仅 cond=B 的 run）：对 profile 每次速度阶跃报
   调节时间（进入 ±0.02 m/s 带并保持 0.5 s）、超调量、阶跃后 3 s 窗 RMSE。

输出: deliverables/C6/analysis/freq_matrix_extra.{csv,md}
用法: python3 scripts/analyze_freq_extra.py [run 目录名...]
"""
import csv
import math
import os
import re
import sys

if "AMENT_PREFIX_PATH" not in os.environ:
    _cmd = 'source /opt/ros/jazzy/setup.bash 2>/dev/null; exec python3 "$0" "$@"'
    os.execvp("bash", ["bash", "-c", _cmd, os.path.abspath(__file__)] + sys.argv[1:])

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from analyze_walk import read_bag          # noqa: E402  （已 ROS 自举时安全）

import mujoco                              # noqa: E402

RA9 = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
EXPERIMENTS = os.path.join(RA9, "experiments")
MJCF = os.path.join(RA9, "install/humanoid_legged_description/share/"
                         "humanoid_legged_description/mjcf/humanoid_legged_control_.xml")
OUT_CSV = os.path.join(RA9, "deliverables/C6/analysis/freq_matrix_extra.csv")
OUT_MD = os.path.join(RA9, "deliverables/C6/analysis/freq_matrix_extra.md")

FEET = ["l_foot_toe", "r_foot_toe", "l_foot_heel", "r_foot_heel"]
# ⚠️ 发布端 topic 命名与接触序错位（HumanoidVisualizer.cpp:80-83 按
# LTOE/LHEEL/RTOE/RHEEL 排，实际接触序 contactNames3DoF =
# l_toe/r_toe/l_heel/r_heel）："LHEEL" 里装的是右脚尖、"RTOE" 里是左脚跟。
# 2026-12-16 用 FK 并排对比确认（差 <5 cm），映射如下：
MARK_TOPIC = {
    "l_foot_toe":  "/humanoid/desiredFeetTrajectory/LTOE",
    "r_foot_toe":  "/humanoid/desiredFeetTrajectory/LHEEL",
    "l_foot_heel": "/humanoid/desiredFeetTrajectory/RTOE",
    "r_foot_heel": "/humanoid/desiredFeetTrajectory/RHEEL",
}
GRID_HZ = 100.0          # 统一采样尺度
BAND = 0.02              # 工况 B 调节带 ±m/s
HOLD = 0.5               # 保持时长 s
# /ground_truth/state = IMU site 位姿（BodyPos/BodyQuat 传感器），非浮动基。
# MJCF <body name="site" pos="-0.3605 0 -0.133"> 相对基座的安装偏置：
IMU_OFFSET = np.array([-0.3605, 0.0, -0.133])

_model = mujoco.MjModel.from_xml_path(MJCF)
_data = mujoco.MjData(_model)
_site_id = {f: mujoco.mj_name2id(_model, mujoco.mjtObj.mjOBJ_SITE, f) for f in FEET}


def steady_window(run_dir):
    """解析 analysis/summary.txt 的 steady window [a, b]；缺失返回 None。"""
    p = os.path.join(run_dir, "analysis", "summary.txt")
    if os.path.exists(p):
        g = re.search(r"steady window: \[([\d.]+), ([\d.]+)\]", open(p, encoding="utf-8").read())
        if g:
            return float(g.group(1)), float(g.group(2))
    return None


def fk_feet(base_pos, base_quat_xyzw, joints):
    """MuJoCo 正解：4 足端点世界坐标 (4,3)。"""
    _data.qpos[0:3] = base_pos
    _data.qpos[3:7] = [base_quat_xyzw[3], base_quat_xyzw[0],
                       base_quat_xyzw[1], base_quat_xyzw[2]]   # → (w,x,y,z)
    _data.qpos[7:7 + len(joints)] = joints
    mujoco.mj_forward(_model, _data)
    return np.array([_data.site_xpos[_site_id[f]].copy() for f in FEET])


def load_run(run_dir):
    bag = os.path.join(run_dir, "bag")
    topics = ["/ground_truth/state", "/jointsPosVel", "/targetTorque", "/cmd_vel"] \
        + list(MARK_TOPIC.values())
    out = {t: [] for t in topics}
    for topic, ts, msg in read_bag(bag, topics):
        if topic == "/ground_truth/state":
            p, q, v = msg.pose.pose.position, msg.pose.pose.orientation, msg.twist.twist.linear
            out[topic].append((ts, p.x, p.y, p.z, q.x, q.y, q.z, q.w, v.x))
        elif topic == "/jointsPosVel":
            out[topic].append((ts, list(msg.data)))
        elif topic == "/targetTorque":
            out[topic].append((ts, list(msg.data)))
        elif topic == "/cmd_vel":
            out[topic].append((ts, msg.linear.x))
        else:
            # marker 的位置语义在 points[0]（pose.position 恒为 0）
            pp = msg.points[0] if msg.points else msg.pose.position
            out[topic].append((ts, pp.x, pp.y, pp.z))
    # 时间轴归一：全部转相对时间（t − 首个 /ground_truth/state 时间戳），
    # 与 analyze_walk 的 t0 口径一致（steady window 等均为相对秒）
    t0 = out["/ground_truth/state"][0][0] if out["/ground_truth/state"] else 0.0
    for k in out:
        out[k] = [(r[0] - t0,) + tuple(r[1:]) for r in out[k]]
    return out


def foot_rmse(raw, win):
    gt = np.array([[float(x) for x in r] for r in raw["/ground_truth/state"]])  # t,x,y,z,qx,qy,qz,qw,vx
    jt_t = np.array([float(r[0]) for r in raw["/jointsPosVel"]])
    jt_q = np.array([list(map(float, r[1])) for r in raw["/jointsPosVel"]])
    if len(gt) == 0 or len(jt_t) == 0:
        return {}, "NA"
    t0, t1 = win if win else (gt[0, 0] + 2.0, gt[-1, 0] - 0.5)
    # 100 Hz 网格 FK
    grid = np.arange(t0, t1, 1.0 / GRID_HZ)
    idx = np.searchsorted(gt[:, 0], grid)
    idx = np.clip(idx, 1, len(gt) - 1)
    # 就近取 gt 样本
    pick = np.where(np.abs(gt[idx, 0] - grid) < np.abs(gt[idx - 1, 0] - grid), idx, idx - 1)
    res, toeh, zd = [], [], []
    markers = {f: np.asarray(raw[MARK_TOPIC[f]], dtype=float).reshape(-1, 4) for f in FEET}
    for k, i in enumerate(pick):
        t = gt[i, 0]
        j = int(np.clip(np.searchsorted(jt_t, t), 1, len(jt_t) - 1))
        j = j if abs(jt_t[j] - t) < abs(jt_t[j - 1] - t) else j - 1
        joints = jt_q[j][0:12]
        # IMU site 位姿 → 浮动基位姿：base_pos = imu_pos − R(q)·offset
        qx, qy, qz, qw = gt[i, 4:8]
        Rm = np.array([
            [1 - 2*(qy*qy + qz*qz), 2*(qx*qy - qz*qw),   2*(qx*qz + qy*qw)],
            [2*(qx*qy + qz*qw),   1 - 2*(qx*qx + qz*qz), 2*(qy*qz - qx*qw)],
            [2*(qx*qz - qy*qw),   2*(qy*qz + qx*qw),   1 - 2*(qx*qx + qy*qy)]])
        base_pos = gt[i, 1:4] - Rm @ IMU_OFFSET
        feet = fk_feet(base_pos, gt[i, 4:8], joints)
        toeh.append(feet[:, 2].min())
        per = []
        for fi, f in enumerate(FEET):
            mt, mv = markers[f][:, 0], markers[f][:, 1:]
            if len(mt) == 0:
                per = None
                break
            m = int(np.clip(np.searchsorted(mt, t), 1, len(mt) - 1))
            m = m if abs(mt[m] - t) < abs(mt[m - 1] - t) else m - 1
            # 主口径=水平（xy）距离：desire z 为常值 0.13（参考足端高度约定），
            # 与 MJCF site z 不同源，z 另记均值偏差不入 RMSE
            per.append(float(np.linalg.norm(feet[fi][:2] - mv[m][:2])))
            zd.append(float(feet[fi][2] - mv[m][2]))
        if per is not None:
            res.append(per)
    if not res:
        return {}, "NA"
    res = np.array(res)                                          # (N,4) 水平距离
    out = {f: float(np.sqrt((res[:, i] ** 2).mean())) for i, f in enumerate(FEET)}
    out["ALL"] = float(np.sqrt((res ** 2).mean()))
    out["Z_BIAS"] = float(np.mean(zd)) if zd else float("nan")
    sanity = f"toe_z_min={min(toeh):.3f}m"
    return out, sanity


def torque_rate(raw):
    t = np.array([float(r[0]) for r in raw["/targetTorque"]])
    tau = np.array([list(map(float, r[1])) for r in raw["/targetTorque"]])
    if len(t) < 10:
        return {}
    grid = np.arange(t[0], t[-1], 1.0 / GRID_HZ)
    tau_r = np.stack([np.interp(grid, t, tau[:, j]) for j in range(tau.shape[1])], axis=1)
    d = np.abs(np.diff(tau_r, axis=0)) * GRID_HZ                  # |dτ/dt| per joint
    return {"tau_rate_rms": float(np.sqrt((d ** 2).mean())),
            "tau_rate_p95": float(np.percentile(d, 95)),
            "tau_rate_max": float(d.max())}


def transition_metrics(raw, params):
    prof = params.get("cmd_vel_profile", "")
    if not prof:
        return {}
    segs = [(float(s.split(":")[0]), float(s.split(":")[1])) for s in prof.split(";")]
    cv_t = np.array([float(r[0]) for r in raw["/cmd_vel"]])
    cv_v = np.array([float(r[1]) for r in raw["/cmd_vel"]])
    gt = np.array([[float(x) for x in r] for r in raw["/ground_truth/state"]])
    if len(cv_t) == 0 or len(gt) == 0:
        return {}
    out = {}
    # 阶跃时刻按 /cmd_vel 实际阶跃值定位——注意 profile 前有 ~8 s 零速重锚段
    # （run_experiment 3.5 步），不能用"首个 cmd_vel + 段时长"推算（2026-12-16 教训：
    # 第一版那样算出的调节时间虚高到 38 s，实为窗口错位）。
    t_prev = cv_t[0]
    step_id = 0
    for i in range(1, len(segs)):
        v_new = segs[i][0]
        step_id += 1
        sel = (np.abs(cv_v - v_new) < 0.01) & (cv_t > t_prev + 1.0)
        if not sel.any():
            continue
        t_step = float(cv_t[sel][0])
        t_prev = t_step
        # 基座前向速度序列（平滑 0.5 s 均值）
        tt = gt[:, 0]
        vx = gt[:, 8]
        changes = cv_t[(cv_t > t_step) & (np.abs(cv_v - v_new) > 0.01)]
        stop = min(tt[-1], changes[0] if len(changes) else tt[-1])
        k = round(0.5 * GRID_HZ)
        # Causal trailing mean, with history before the step and no zero padding.
        grid = t_step + np.arange(1-k, (stop-t_step)*GRID_HZ) / GRID_HZ
        if len(grid) < k or grid[0] < tt[0]:
            continue
        tt2 = grid[k-1:]
        sm = np.convolve(np.interp(grid, tt, vx), np.ones(k) / k, mode="valid")
        err = sm - v_new
        # 调节时间：进入 ±BAND 并保持 HOLD
        settle = float("nan")
        need = round(HOLD * GRID_HZ) + 1
        inb = np.abs(err) <= BAND
        for j in range(len(inb) - need + 1):
            if inb[j:j + need].all():
                settle = tt2[j] - t_step
                break
        # 超调量：阶跃方向上超出目标的最大值
        direction = np.sign(v_new - segs[i - 1][0])
        over = err * direction
        overshoot = float(max(0.0, over.max()))
        # 阶跃后 3 s 窗 RMSE
        w3 = (tt2 >= t_step) & (tt2 < t_step + 3.0)
        rmse3 = float(np.sqrt((err[w3] ** 2).mean())) if w3.sum() > 10 else float("nan")
        out[f"step{step_id}_to"] = v_new
        out[f"step{step_id}_settle_s"] = settle
        out[f"step{step_id}_overshoot"] = overshoot
        out[f"step{step_id}_rmse3s"] = rmse3
    return out


def read_params(run_dir):
    p = {}
    path = os.path.join(run_dir, "params.txt")
    if os.path.exists(path):
        for line in open(path, encoding="utf-8"):
            if "=" in line:
                k, v = line.rstrip("\n").split("=", 1)
                p[k] = v
    return p


def analyze_one(run_dir):
    name = os.path.basename(run_dir)
    parts = name.split("_")
    cfg, cond, rep = (parts[2], parts[3], parts[4]) if len(parts) >= 5 else ("?", "?", "?")
    print(f"[extra] {name}", flush=True)
    raw = load_run(run_dir)
    win = steady_window(run_dir)
    fr, sanity = foot_rmse(raw, win)
    tr = torque_rate(raw)
    row = {"run": name, "cfg": cfg, "cond": cond, "rep": rep,
           "win_start": f"{win[0]:.1f}" if win else "NA",
           "foot_rmse_xy": f"{fr.get('ALL', float('nan')):.4f}" if fr else "NA"}
    for f in FEET:
        row[f"foot_rmse_{f}"] = f"{fr[f]:.4f}" if f in fr else "NA"
    row["foot_z_bias"] = f"{fr.get('Z_BIAS', float('nan')):.4f}" if fr else "NA"
    row["fk_sanity"] = sanity
    for k, v in tr.items():
        row[k] = f"{v:.1f}"
    if cond == "B":
        for k, v in transition_metrics(raw, read_params(run_dir)).items():
            row[k] = f"{v:.3f}" if isinstance(v, float) else v
    return row


def main():
    if len(sys.argv) > 1:
        runs = [os.path.join(EXPERIMENTS, r.rstrip("/")) for r in sys.argv[1:]]
    else:
        runs = sorted(os.path.join(EXPERIMENTS, d) for d in os.listdir(EXPERIMENTS)
                      if d.startswith("sim_freq_") and os.path.isdir(os.path.join(EXPERIMENTS, d)))
    from concurrent.futures import ProcessPoolExecutor
    runs = [d for d in runs if os.path.basename(d).split("_")[2] in
            {"B","M1","M2","M4","W1","W2","W4"} and int(d.split("_")[-1]) <= 3]
    with ProcessPoolExecutor(max_workers=int(os.getenv("EXTRA_WORKERS", "4"))) as pool:
        rows = list(pool.map(analyze_one, runs))

    cols = ["run", "cfg", "cond", "rep", "win_start", "foot_rmse_xy"]
    cols += [f"foot_rmse_{f}" for f in FEET]
    cols += ["foot_z_bias", "fk_sanity", "tau_rate_rms", "tau_rate_p95", "tau_rate_max"]
    # 增量合并：保留既有 CSV 中本次未重算的 run（指定 run 重算时不丢其它行）
    if os.path.exists(OUT_CSV) and len(sys.argv) > 1:
        old = {r["run"]: r for r in csv.DictReader(open(OUT_CSV))}
        for name, r in old.items():
            if name not in {x["run"] for x in rows}:
                rows.append(r)
    tcols = sorted({c for r in rows for c in r if c.startswith("step")})
    cols += tcols
    os.makedirs(os.path.dirname(OUT_CSV), exist_ok=True)
    with open(OUT_CSV, "w", newline="") as f:
        w = csv.DictWriter(f, lineterminator="\n", fieldnames=cols, restval="NA")
        w.writeheader()
        w.writerows(rows)

    rows = [r for r in rows if open(os.path.join(EXPERIMENTS, r["run"], "analysis", "summary.txt")).readline().startswith("STATUS: VALID")]
    lines = ["# 调频矩阵补算：足端 RMSE / 力矩变化率 / 工况 B 过渡指标", "",
             "脚本: scripts/analyze_freq_extra.py（主矩阵63次，聚合排除失效试次）", "",
             "## 按 (配置, 工况) 聚合 mean±std", "",
             "| 配置 | 工况 | 足端RMSE_xy(m) | dτ/dt RMS | dτ/dt P95 | dτ/dt max |",
             "|" + "---|" * 6]
    for cfg in ["M1", "M2", "B", "M4", "W1", "W2", "W4"]:
        for cond in ["A", "B", "C"]:
            lines.append(f"| {cfg} | {cond} | {_agg2(rows, cfg, cond, 'foot_rmse_xy')} "
                         f"| {_agg2(rows, cfg, cond, 'tau_rate_rms')} | {_agg2(rows, cfg, cond, 'tau_rate_p95')} "
                         f"| {_agg2(rows, cfg, cond, 'tau_rate_max')} |")
    lines += ["", "## 工况 B 过渡指标（逐 run）", ""]
    bcols = ["run"] + tcols
    lines.append("| " + " | ".join(bcols) + " |")
    lines.append("|" + "---|" * len(bcols))
    for r in rows:
        if r["cond"] == "B":
            lines.append("| " + " | ".join(str(r.get(c, "NA")) for c in bcols) + " |")
    lines += ["", "## 口径", "",
              "- 足端 RMSE_xy：MuJoCo 正解（/ground_truth/state 为 IMU site 位姿，按 MJCF "
              "偏置 (-0.3605,0,-0.133) 反推浮动基 + /jointsPosVel 前 12 位）对 "
              "/humanoid/desiredFeetTrajectory 规划位置，水平距离、时间最近邻；窗口=steady window。",
              "- ⚠️ 发布端 topic 与接触序错位（HumanoidVisualizer.cpp:80-83）：'LHEEL' 实为右脚尖、"
              "'RTOE' 实为左脚跟，本脚本已按 FK 并排对比重映射（差 <5 cm）。",
              "- desire z 为常值 0.13（参考足端高度约定），与 MJCF site z 不同源：foot_z_bias 只记均值偏差，不入 RMSE。",
              "- marker 位置在 points[0]（pose.position 恒 0），为参考轨迹单点。",
              "- fk_sanity 的 toe_z_min 近 0 为正解/关节序自洽佐证（支撑期足端贴地）。",
              "- 力矩变化率：/targetTorque 统一 100 Hz 重采样后 |dτ/dt|，跨 12 关节合并。",
              "- 工况 B：速度插值至100 Hz，取0.5 s后向均值，截断于下一指令。调节时间=进入 ±0.02 m/s 带并保持 0.5 s；超调=阶跃方向超出目标峰值；"
              "rmse3s=阶跃后 3 s 窗。"]
    with open(OUT_MD, "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")
    print(f"[extra] -> {OUT_MD}")


def _agg2(rows, cfg, cond, key):
    vs = [float(r[key]) for r in rows
          if r["cfg"] == cfg and r["cond"] == cond and r.get(key, "NA") not in ("NA", "")]
    if not vs:
        return "NA"
    m = float(np.mean(vs))
    s = float(np.std(vs, ddof=1)) if len(vs) > 1 else 0.0
    return f"{m:.4f}±{s:.4f}"


if __name__ == "__main__":
    main()
