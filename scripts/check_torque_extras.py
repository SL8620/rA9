#!/usr/bin/env python3
"""D10 + D9③：力矩误差峰值逐关节归属 与 并联踝电机侧力矩映射饱和统计。

D10（R1-m9）：仿真基线 9 run 的力矩跟踪误差（/targetTorque − 执行器出力，
   与 6.4.3 同口径）在稳态窗内的单样本极值，按关节归属并给出该时刻逐关节分解。
D9③（6.4.3 三侧面之三）：踝俯仰/滚转力矩指令经式(5.41) 力矩映射
   τ_m = J_ank(η)^{-T} τ_a 折算到电机侧，对单电机峰值 112 N·m（SETZ70-1EB）
   与连续堵转 20 N·m 统计饱和比例与姿态分布（左踝，镜像对称同量级）。
   η 由 URDF 正运动学取足端相对零位姿态的俯仰/滚转（Ry(φ)Rx(ψ)）。

D9①摩擦锥利用率与 s_c 松弛量：录包未记录接触力分配/松弛变量（/controlInput
   为 MuJoCo 控制输入），离线不可算，需补记话题后重跑——不输出虚构数值。
输出: rA9/deliverables/C6/analysis/torque_extras_check.txt
"""
import os
import sys

import numpy as np

if "AMENT_PREFIX_PATH" not in os.environ:
    _cmd = 'source /opt/ros/jazzy/setup.bash 2>/dev/null; exec python3 "$0" "$@"'
    os.execvp("bash", ["bash", "-c", _cmd, os.path.abspath(__file__)] + sys.argv[1:])

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import analyze_walk as aw                      # noqa: E402
import check_ankle_mapping as cam              # noqa: E402
from check_selfconsistency import parse_urdf_chain, fk_urdf, URDF  # noqa: E402

BASE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
OUT = os.path.join(BASE, "deliverables", "C6", "analysis", "torque_extras_check.txt")
SIM = os.path.join(BASE, "sim_data")

JOINT_NAMES = ["L_HipRoll", "L_HipYaw", "L_HipPitch", "L_Knee", "L_AnklePitch", "L_AnkleRoll",
               "R_HipRoll", "R_HipYaw", "R_HipPitch", "R_Knee", "R_AnklePitch", "R_AnkleRoll"]
RUNS = [(f"sim_base_v{v}_2{r}", cmd) for v, cmd in [("00", 0.0), ("01", 0.1), ("03", 0.3)]
        for r in "123"]

MOTOR_PEAK, MOTOR_CONT = 112.0, 20.0   # SETZ70-1EB 输出端（N·m）


def steady_span(data, cmd):
    """复刻 analyze_walk 主流程的稳态窗（含步态收敛下界）"""
    gt_t, gt_v = data["/ground_truth/state"]
    if not len(gt_t):
        return None
    vx = gt_v[:, 0]
    cv_t, cv_v = data["/cmd_vel"]
    t_cmd = float(cv_t[np.flatnonzero(np.abs(cv_v[:, 0]) > 1e-6)[0]]) \
        if len(cv_t) and np.any(np.abs(cv_v[:, 0]) > 1e-6) else float(gt_t[0])
    band = max(0.05, 0.3 * abs(cmd))
    t_gait = None
    cc_t, cc_v = data["/cmd_contactFlag"]
    if len(cc_t) > 100:
        d = cc_v.mean(axis=1)
        dt_cc = float(np.median(np.diff(cc_t)))
        k = max(1, int(aw.GAIT_SMOOTH_S / max(dt_cc, 1e-6)))
        cs_ = np.concatenate(([0.0], np.cumsum(d)))
        sm = np.full(len(d), np.nan)
        if len(d) > k:
            sm[k - 1:] = (cs_[k:] - cs_[:-k]) / k
        fin = float(np.nanmean(d[-k:]))
        valid = np.where(np.isfinite(sm))[0]
        off = valid[np.abs(sm[valid] - fin) > aw.GAIT_TOL]
        if len(off):
            settle = int(off[-1] + 1)
            if 0 <= settle < len(cc_t):
                t_gait = float(cc_t[settle])
    i0, i1, _ = aw.steady_window(gt_t, vx, cmd, band, t_cmd, False, t_gait)
    return float(gt_t[i0]), float(gt_t[min(i1, len(gt_t)) - 1])


def eta_from_q(joints, q6):
    """足端相对零位姿态的 (φ,ψ)：R_rel = Ry(φ)Rx(ψ)"""
    T = fk_urdf(joints, q6)
    T0 = fk_urdf(joints, np.zeros(6))
    R = T0[5][:3, :3].T @ T[5][:3, :3]
    psi = -np.arcsin(np.clip(R[1, 2], -1, 1))
    phi = np.arctan2(R[0, 2], R[2, 2])
    return float(phi), float(psi)


def main():
    joints = parse_urdf_chain(URDF)
    lines = ["# D10 + D9③ 力矩补充统计（check_torque_extras.py）",
             "误差口径 = /targetTorque − 执行器出力（与 6.4.3 一致）；稳态窗复刻 analyze_walk"]

    d10_rows = []
    peak_samples = []
    sat_stat = []
    for name, cmd in RUNS:
        bag = os.path.join(SIM, name, "bag")
        if not os.path.isdir(bag):
            lines.append(f"[skip] {name}: 无 bag")
            continue
        data = aw.load(bag)
        span = steady_span(data, cmd)
        if span is None:
            continue
        w_lo, w_hi = span
        tgt_t, tgt_v = data["/targetTorque"]
        real_t, real_v = data["/realTorque"]
        has_ctrl = len(data["/controlInput"][0]) > 0
        if not has_ctrl:                      # 旧语义回填（与 analyze_walk 一致）
            real_v = np.clip(real_v, -aw.TORQUE_LIMITS, aw.TORQUE_LIMITS)
        if not len(tgt_t):
            continue
        m = (tgt_t >= w_lo) & (tgt_t <= w_hi)
        if not m.any():
            continue
        tt, tv = tgt_t[m], tgt_v[m][:, :12]
        rv = aw.nearest_align(real_t, real_v[:, :12], tt)
        err = tv - rv
        flat = np.abs(err)
        j = int(np.argmax(flat))
        ri, ji = np.unravel_index(j, flat.shape)
        order = np.argsort(-np.abs(err[ri]))
        peak_samples.append((name, float(tt[ri] - tt[0]), JOINT_NAMES[ji],
                             float(err[ri, ji]), [float(err[ri, o]) for o in order[:3]],
                             [JOINT_NAMES[o] for o in order[:3]]))

        # ---- D9③ 左踝电机侧映射（每 5 个样本取 1）----
        jt, jv = data["/jointsPosVel"]
        q = aw.nearest_align(jt, jv[:, :6], tt)[::5]
        ta = err  # 占位避免误用
        ta = tv[::5][:, [4, 5]] - 0          # 踝俯仰/滚转力矩指令（τ_a 口径 = 指令）
        tm_rows = []
        etas = []
        for qi, ti in zip(q, ta):
            phi, psi = eta_from_q(joints, qi)
            J = cam.jank(np.array([phi, psi]))
            try:
                tm = np.linalg.solve(J.T, ti)
            except np.linalg.LinAlgError:
                continue
            tm_rows.append(tm)
            etas.append((phi, psi))
        if tm_rows:
            tm = np.array(tm_rows)
            etas = np.array(etas)
            absmax = np.abs(tm).max()
            sat_peak = float((np.abs(tm) > MOTOR_PEAK).mean())
            sat_cont = float((np.abs(tm) > MOTOR_CONT).mean())
            worst = np.abs(tm).max(axis=1)
            k = int(np.argmax(worst))
            sat_stat.append((name, absmax, sat_peak, sat_cont,
                             float(etas[k, 0]), float(etas[k, 1])))

    lines.append("\n## D10 力矩误差峰值逐关节归属（稳态窗单样本极值）")
    for name, t, jn, val, top3v, top3n in peak_samples:
        lines.append(f"{name}: t={t:.2f}s 峰值 {val:.1f} N·m 归属 {jn}；"
                     f"该时刻前三 {list(zip(top3n, [round(v,1) for v in top3v]))}")
    if peak_samples:
        js = [p[2] for p in peak_samples]
        lines.append(f"归属分布: { {n: js.count(n) for n in set(js)} }")
        lines.append(f"极值范围 {min(p[3] for p in peak_samples):.1f} ～ {max(p[3] for p in peak_samples):.1f} N·m")

    lines.append("\n## D9③ 左踝电机侧力矩映射饱和（τ_m = J_ank(η)^{-T} τ_a，单电机峰值 112/连续 20 N·m）")
    for name, absmax, sp, sc, phi, psi in sat_stat:
        lines.append(f"{name}: |τ_m|max {absmax:.1f} N·m，超峰值占比 {sp*100:.3f}%，"
                     f"超连续占比 {sc*100:.2f}%，|τ_m|max 姿态 (φ={phi:.3f}, ψ={psi:.3f}) rad")
    if sat_stat:
        lines.append(f"全批: |τ_m|max {max(s[1] for s in sat_stat):.1f} N·m，"
                     f"超峰值占比均值 {np.mean([s[2] for s in sat_stat])*100:.3f}%")

    lines.append("\n## D9①② / D11③④ 数据可得性结论")
    lines.append("录包未记录接触力分配 f_c 与松弛变量 s_c（/controlInput 为 MuJoCo 控制输入），")
    lines.append("摩擦锥利用率、s_c 统计、(5.10) 残差与 (4.13) 预测偏差均无法离线计算，")
    lines.append("需在仿真侧补记接触力/松弛变量话题后重跑统计——不输出估算值。")

    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    with open(OUT, "w") as f:
        f.write("\n".join(lines) + "\n")
    print("\n".join(lines))
    print(f"\n-> {os.path.abspath(OUT)}")


if __name__ == "__main__":
    main()
