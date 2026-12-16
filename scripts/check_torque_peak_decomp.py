#!/usr/bin/env python3
"""力矩跟踪误差峰值逐时刻分账（6.4.3 闭环判据）+ 实机运行界越界成因检验（6.5.3 候选机制）。

分账口径（仿真基线 9 run，稳态窗，与 6.4.3/表6.4 同口径）：
  e(t,j)   = /targetTorque − /realTorque      （新语义 bag：/realTorque=qfrc_actuator）
  PD(t,j)  = targetKp⊙(targetPos−q) + targetKd⊙(targetVel−qd)   （逐样本记录的增益与参考）
  ff(t,j)  = /targetTorque − PD                （隐含前馈 = 式(5.5)的 τ_ff）
  res(t,j) = ff − /realTorque = e − PD         （执行侧残差：模型层钳制/执行器瞬态）
逐时刻分账给出 |PD|/|e| 与 |res|/|e| 占比；大误差样本（|e|>50 N·m）合并占比同给。
峰值时刻与接触切换（/simContactFlag 沿）距离、关节位置指令单步跳变一并给出。
|ff| 对 task_.info torqueLimitsTask 的贴界检查辅助判"限幅损失"归属。

实机越界检验（6.5.3 候选机制 = PD 反馈项叠加于饱和前馈）：
  对实机各 run /targetTorque 逐次极值时刻分解 ff 与 PD；
  检验 ff 是否贴 torqueLimitsTask 界、PD 幅值是否覆盖观测越界量。
  实机无 /targetKd 话题，D 项用 5.2.2 节配置常数 [0.7,0.7,0.6,0.6,0.15,0.05]（左右同）；
  Kd≤0.7、速度误差 ~1 rad/s 量级 → D 项 <1 N·m，不影响占比结论。

输出: rA9/deliverables/C6/analysis/torque_peak_decomp.txt
用法: python3 check_torque_peak_decomp.py [sim|real|all]   （默认 all）
"""
import os
import sys

import numpy as np

if "AMENT_PREFIX_PATH" not in os.environ:
    _ra9 = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    _cmd = ('source /opt/ros/jazzy/setup.bash 2>/dev/null; '
            'source %s/install/setup.bash 2>/dev/null; exec python3 "$0" "$@"' % _ra9)
    os.execvp("bash", ["bash", "-c", _cmd, os.path.abspath(__file__)] + sys.argv[1:])

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import analyze_walk as aw                      # noqa: E402
from check_torque_extras import steady_span, RUNS, JOINT_NAMES   # noqa: E402

BASE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
OUT = os.path.join(BASE, "deliverables", "C6", "analysis", "torque_peak_decomp.txt")
SIM = os.path.join(BASE, "sim_data")
REAL = os.path.join(BASE, "real")

SIM_WANT = {"/targetTorque", "/realTorque", "/targetPos", "/targetVel",
            "/targetKp", "/targetKd", "/jointsPosVel", "/simContactFlag",
            "/cmd_contactFlag", "/ground_truth/state", "/cmd_vel", "/controlInput"}
REAL_WANT = {"/targetTorque", "/realTorque", "/targetPos", "/targetVel",
             "/targetKp", "/jointsPosVel", "/cmd_contactFlag", "/realContactFlag",
             "/controlInput", "/cmd_vel", "/humanoid_mpc_observation"}
KD_CONST = np.array([0.7, 0.7, 0.6, 0.6, 0.15, 0.05] * 2)   # 5.2.2 节配置（实机无 /targetKd）
BIG = 50.0        # 大误差样本阈值 [N·m]
SWITCH_WIN = 0.03  # 峰值-接触切换时间邻窗 [s]


def load_want(bag_dir, want):
    t, v = {k: [] for k in want}, {k: [] for k in want}
    for topic, ts, msg in aw.read_bag(bag_dir, want):
        row = aw.extract(msg)
        if row is None:
            continue
        t[topic].append(ts)
        v[topic].append(row)
    out = {}
    for k in want:
        tt = np.asarray(t[k], dtype=float)
        vv = np.asarray(v[k], dtype=float)
        if vv.size == 0:
            vv = np.zeros((0, 1))
        elif vv.ndim == 1:
            vv = vv.reshape(-1, 1)
        out[k] = (tt, vv)
    return out


def align12(data, key, grid):
    """把 12 维话题对齐到 grid；返回 (N,12)。"""
    t, v = data[key]
    if not len(t):
        return np.zeros((len(grid), 12))
    return aw.nearest_align(t, v[:, :12], grid)


def decomp(data, has_kd=True):
    """在 /targetTorque 时间轴上给出 (grid, e, PD, ff, res)，均 (N,12)。"""
    tt, tv = data["/targetTorque"]
    grid = tt
    tv = tv[:, :12]
    rt, rv = data["/realTorque"]
    has_ctrl = len(data["/controlInput"][0]) > 0
    rv = rv[:, :12]
    if len(rt) and not has_ctrl:          # 旧语义回填（与 analyze_walk/check_torque_extras 一致）
        rv = np.clip(rv, -aw.TORQUE_LIMITS, aw.TORQUE_LIMITS)
    real = aw.nearest_align(rt, rv, grid) if len(rt) else np.zeros_like(tv)
    tp = align12(data, "/targetPos", grid)
    tq = align12(data, "/jointsPosVel", grid)
    tvv = align12(data, "/targetVel", grid)
    jt, jv = data["/jointsPosVel"]
    if jv.shape[1] >= 24:
        qd = aw.nearest_align(jt, jv[:, 12:24], grid)
    else:
        qd = np.gradient(tq, np.clip(np.gradient(grid), 1e-4, None), axis=0)
    kp = align12(data, "/targetKp", grid)
    if has_kd:
        kd = align12(data, "/targetKd", grid)
    else:
        kd = np.tile(KD_CONST, (len(grid), 1))
    pd_term = kp * (tp - tq) + kd * (tvv - qd)
    e = tv - real
    ff = tv - pd_term
    res = e - pd_term
    return grid, e, pd_term, ff, res, tp


def switch_dist(grid, data):
    st, sv = data["/simContactFlag"]
    if not len(st):
        st, sv = data["/cmd_contactFlag"]
    if len(st) < 2:
        return np.full(len(grid), np.inf)
    sw = st[np.flatnonzero(np.diff(sv.mean(axis=1)) != 0) + 1]
    if not len(sw):
        return np.full(len(grid), np.inf)
    return np.abs(grid[:, None] - sw[None, :]).min(axis=1)


def share_report(e, pd_term, res, mask):
    ae = np.abs(e[mask])
    if not ae.size:
        return None
    ap = np.abs(pd_term[mask])
    ar = np.abs(res[mask])
    big = ae > BIG
    out = {
        "n": int(ae.size),
        "sum_share_pd": float(ap.sum() / max(ae.sum(), 1e-9)),
        "sum_share_res": float(ar.sum() / max(ae.sum(), 1e-9)),
        "n_big": int(big.sum()),
    }
    if big.any():
        out["big_share_pd"] = float(ap[big].sum() / max(ae[big].sum(), 1e-9))
        out["big_share_res"] = float(ar[big].sum() / max(ae[big].sum(), 1e-9))
        out["big_med_share_pd"] = float(np.median(ap[big] / np.maximum(ae[big], 1e-9)))
        out["big_med_share_res"] = float(np.median(ar[big] / np.maximum(ae[big], 1e-9)))
    return out


def run_sim(lines):
    lines.append("")
    lines.append("## 仿真基线 9 run 峰值逐时刻分账（稳态窗；e=/targetTorque−/realTorque）")
    lines.append("PD=targetKp⊙(targetPos−q)+targetKd⊙(targetVel−qd)，ff=/targetTorque−PD，res=e−PD")
    peaks, agg = [], []
    for name, cmd in RUNS:
        bag = os.path.join(SIM, name, "bag")
        if not os.path.isdir(bag):
            lines.append(f"[skip] {name}: 无 bag")
            continue
        data = load_want(bag, SIM_WANT)
        span = steady_span(data, cmd)
        if span is None:
            lines.append(f"[skip] {name}: 无 ground_truth")
            continue
        w_lo, w_hi = span
        grid, e, pd_term, ff, res, tp = decomp(data, has_kd=True)
        m = (grid >= w_lo) & (grid <= w_hi)
        if not m.any():
            lines.append(f"[skip] {name}: 稳态窗空")
            continue
        g, e, p, f, r = grid[m], e[m], pd_term[m], ff[m], res[m]
        tpm = tp[m]
        sd = switch_dist(g, data)
        flat = np.abs(e)
        ri, ji = np.unravel_index(int(np.argmax(flat)), flat.shape)
        lim = aw.TORQUE_LIMITS[ji]
        d_jump = float(np.abs(np.diff(tpm[max(0, ri - 1):ri + 2, ji])).max()) if len(g) > 2 else 0.0
        peaks.append((name, ji, float(e[ri, ji]), float(p[ri, ji]), float(f[ri, ji]),
                      float(r[ri, ji]), float(sd[ri]), d_jump, float(lim)))
        lines.append(
            f"{name}: 峰 t={g[ri]-g[0]:.2f}s {JOINT_NAMES[ji]} e={e[ri, ji]:+.1f} "
            f"PD={p[ri, ji]:+.1f} ff={f[ri, ji]:+.1f} res={r[ri, ji]:+.1f} "
            f"|PD/e|={abs(p[ri, ji]/e[ri, ji]):.2f} |res/e|={abs(r[ri, ji]/e[ri, ji]):.2f} "
            f"|ff|/LIM={abs(f[ri, ji])/lim:.2f} 距接触切换{sd[ri]*1e3:.0f} ms "
            f"指令单步跳变{d_jump:.3f} rad")
        s = share_report(e, p, r, np.ones(len(g), bool))
        agg.append((name, s))
    if peaks:
        arr = np.array([[abs(pd_ / e_), abs(rs / e_)] for _, _, e_, pd_, _, rs, _, _, _ in peaks
                        if abs(e_) > 1e-9])
        lines.append("")
        lines.append(f"峰值时刻占比：|PD/e| 中位 {np.median(arr[:, 0]):.2f}（范围 {arr[:, 0].min():.2f}~{arr[:, 0].max():.2f}），"
                     f"|res/e| 中位 {np.median(arr[:, 1]):.2f}（范围 {arr[:, 1].min():.2f}~{arr[:, 1].max():.2f}）")
        dsw = np.array([s for *_, s, _, _ in peaks])
        dj = np.array([j for *_, j, _ in peaks])
        lines.append(f"峰值距最近接触切换 中位 {np.median(dsw)*1e3:.0f} ms（范围 {dsw.min()*1e3:.0f}~{dsw.max()*1e3:.0f} ms）；"
                     f"峰值±1样本指令单步跳变 中位 {np.median(dj):.3f} rad（范围 {dj.min():.3f}~{dj.max():.3f}）")
        sb = [s for _, s in agg if s and s.get("n_big")]
        if sb:
            lines.append(f"大误差样本（|e|>{BIG:.0f} N·m）合并：n={sum(s['n_big'] for s in sb)}，"
                         f"|PD|/|e| 加权 {np.average([s['big_share_pd'] for s in sb], weights=[s['n_big'] for s in sb]):.2f}，"
                         f"|res|/|e| 加权 {np.average([s['big_share_res'] for s in sb], weights=[s['n_big'] for s in sb]):.2f}")
            lines.append(f"大误差样本占比中位：|PD/e| {np.median([s['big_med_share_pd'] for s in sb]):.2f}，"
                         f"|res/e| {np.median([s['big_med_share_res'] for s in sb]):.2f}")


def run_real(lines):
    lines.append("")
    lines.append("## 实机逐次极值时刻分解（检验 6.5.3 候选机制：PD 叠加于饱和前馈）")
    lines.append("ff=/targetTorque−PD（PD 用逐样本 /targetKp＋配置 Kd），界=task_.info torqueLimitsTask 200/200/320/320/200/200")
    rows = []
    over = []          # (joint_idx, cmd, ff, pd) for cmd beyond per-joint limit
    runs = sorted(d for d in os.listdir(REAL)
                  if os.path.isdir(os.path.join(REAL, d, "bag")) or
                  os.path.exists(os.path.join(REAL, d, "metadata.yaml")))
    for name in runs:
        bag = os.path.join(REAL, name, "bag")
        if not os.path.isdir(bag):
            bag = os.path.join(REAL, name)     # bag_0.mcap + metadata.yaml 平铺在 run 目录
        try:
            data = load_want(bag, REAL_WANT)
        except Exception as ex:
            lines.append(f"[skip] {name}: {ex}")
            continue
        tt, tv = data["/targetTorque"]
        if not len(tt):
            lines.append(f"[skip] {name}: 无 /targetTorque")
            continue
        grid, e, pd_term, ff, res, _ = decomp(data, has_kd=False)
        lim = aw.TORQUE_LIMITS
        for j in range(12):
            k = int(np.argmax(np.abs(tv[:, j])))
            rows.append((name, j, float(tv[k, j]), float(ff[k, j]), float(pd_term[k, j]),
                         float(ff[k, j] / lim[j])))
        m_over = np.abs(tv) > lim[None, :]
        if m_over.any():
            for jj in np.unique(np.nonzero(m_over)[1]):
                sel = m_over[:, jj]
                over.append((jj, float(np.median(tv[sel, jj])), float(np.median(ff[sel, jj])),
                             float(np.median(pd_term[sel, jj])), int(sel.sum())))
    hip = [r for r in rows if r[1] in (0, 6)]        # 髋滚转
    knee = [r for r in rows if r[1] in (3, 9)]       # 膝俯仰
    for tag, rs in (("髋滚转", hip), ("膝俯仰", knee)):
        if not rs:
            continue
        cmd = np.array([r[2] for r in rs])
        f = np.array([r[3] for r in rs])
        p = np.array([r[4] for r in rs])
        fr = np.array([r[5] for r in rs])
        lines.append(f"{tag} 逐次极值（n={len(rs)}）：/targetTorque 中位 {np.median(cmd):.1f}（{cmd.min():.1f}~{cmd.max():.1f}）；"
                     f"ff 中位 {np.median(f):.1f}（{f.min():.1f}~{f.max():.1f}），ff/界 中位 {np.median(fr):.2f}；"
                     f"PD 中位 {np.median(p):.1f}（{p.min():.1f}~{p.max():.1f}）")
    if over:
        lines.append("越界样本（|/targetTorque|>对应界）逐关节中位分解：")
        for jj, c, f, p, n in sorted(over):
            lines.append(f"  {JOINT_NAMES[jj]}: n={n} 指令中位 {c:+.1f} = ff {f:+.1f} + PD {p:+.1f} "
                         f"（ff/界 {abs(f)/aw.TORQUE_LIMITS[jj]:.2f}）")
    else:
        lines.append("全批未见 |指令|>界的样本（与预期不符，检查回填/语义）")


def main():
    part = sys.argv[1] if len(sys.argv) > 1 else "all"
    lines = ["# 力矩峰值逐时刻分账 + 实机越界成因检验（check_torque_peak_decomp.py）"]
    if part in ("sim", "all"):
        run_sim(lines)
    if part in ("real", "all"):
        run_real(lines)
    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    with open(OUT, "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")
    print("\n".join(lines))
    print(f"\n-> {OUT}")


if __name__ == "__main__":
    main()
