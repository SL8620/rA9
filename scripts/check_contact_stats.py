#!/usr/bin/env python3
"""B1：接触力补记后的 sim 侧统计（f_c/s_c 相关四项 + B4 峰值成因）。

- ① 摩擦锥利用率 |f_xy|/(μ f_z)（按接触点，μ=0.7）
- ② s_c 支撑约束违反代理：计划支撑段支撑点速度（foot_vel_estimate）
- ③ (5.10) 浮动基 EOM 残差：mj_rne 得 M q̈+h，与 S^T τ_j + Σ J_i^T f_i 对账
- ④ (4.13) 质心动力学预测偏差：以记录 f_c 积分 (4.13) vs 实际演化，随预测步增长
- ⑤ B4：力矩误差峰值时刻的 /targetPos 指令跳变核查

接触力顺序按 task.info：[left toe, right toe, left heel, right heel]。
用法: check_contact_stats.py <run_dir> [--out FILE]
"""
import argparse
import os
import sys

import numpy as np

if "AMENT_PREFIX_PATH" not in os.environ:
    _cmd = 'source /opt/ros/jazzy/setup.bash 2>/dev/null; exec python3 "$0" "$@"'
    os.execvp("bash", ["bash", "-c", _cmd, os.path.abspath(__file__)] + sys.argv[1:])

import mujoco  # noqa: E402
from scipy.spatial.transform import Rotation as R  # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

MJCF = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src",
                    "humanoid_control", "humanoid_legged_description",
                    "mjcf", "humanoid_legged_control_.xml")
MU = 0.7
GEOMS = ["l_foot_toe", "r_foot_toe", "l_foot_heel", "r_foot_heel"]  # 对应 f_c 顺序
PT_NAMES = ["L_toe", "R_toe", "L_heel", "R_heel"]


# ---------------- bag 读取（复制 analyze_walk 的最小骨架） ----------------
def read_bag(bag_dir, want):
    from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions
    from nav_msgs.msg import Odometry
    from std_msgs.msg import Float32MultiArray, Int8MultiArray
    reader = SequentialReader()
    reader.open(StorageOptions(uri=bag_dir, storage_id="mcap"),
                ConverterOptions(input_serialization_format="cdr",
                                 output_serialization_format="cdr"))
    import rclpy.serialization as ser
    known = {"/ground_truth/state": Odometry,
             "/jointsPosVel": Float32MultiArray,
             "/contactForce": Float32MultiArray,
             "/targetTorque": Float32MultiArray,
             "/targetPos": Float32MultiArray,
             "/cmd_contactFlag": Int8MultiArray,
             "/foot_vel_estimate": Float32MultiArray,
             "/controlInput": Float32MultiArray,
             "/realTorque": Float32MultiArray}
    types = {t.name: known[t.name] for t in reader.get_all_topics_and_types()
             if t.name in known and t.name in want}
    while reader.has_next():
        topic, data, t = reader.read_next()
        if topic not in types:
            continue
        yield topic, t * 1e-9, ser.deserialize_message(data, types[topic])


def load(bag_dir):
    want = {"/ground_truth/state", "/jointsPosVel", "/contactForce",
            "/targetTorque", "/targetPos", "/cmd_contactFlag", "/foot_vel_estimate",
            "/controlInput", "/realTorque"}
    out = {k: ([], []) for k in want}
    for topic, ts, msg in read_bag(bag_dir, want):
        t, v = out[topic]
        if topic == "/ground_truth/state":
            row = ([msg.pose.pose.position.x, msg.pose.pose.position.y,
                    msg.pose.pose.position.z],
                   [msg.pose.pose.orientation.x, msg.pose.pose.orientation.y,
                    msg.pose.pose.orientation.z, msg.pose.pose.orientation.w],
                   [msg.twist.twist.linear.x, msg.twist.twist.linear.y,
                    msg.twist.twist.linear.z],
                   [msg.twist.twist.angular.x, msg.twist.twist.angular.y,
                    msg.twist.twist.angular.z])
        elif hasattr(msg, "data"):
            row = [float(x) for x in msg.data]
        else:
            continue
        t.append(ts)
        v.append(row)
    return out


def flat(v):
    """混合嵌套列表 → 一维 float 数组序列"""
    out = []
    for row in v:
        f = []
        for x in row:
            if isinstance(x, list):
                f.extend(x)
            else:
                f.append(x)
        out.append(f)
    return np.asarray(out, dtype=float)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run_dir")
    ap.add_argument("--out", default=None)
    ap.add_argument("--mu", type=float, default=MU)
    ap.add_argument("--sub", type=int, default=5, help="残差/预测统计的子采样步")
    a = ap.parse_args()
    bag = os.path.join(a.run_dir, "bag")
    if not os.path.isdir(bag):
        bag = os.path.join(a.run_dir, "bag_0.mcap")
        bag = a.run_dir if os.path.isfile(bag) else bag

    d = load(bag if os.path.isdir(bag) else a.run_dir)
    lines = [f"# B1 接触力统计（check_contact_stats.py）：{a.run_dir}"]

    # 活跃窗：/realTorque 仅在仿真非暂停时发布，其时间跨度=物理活跃段，
    # 录包时间戳可能远长于活跃段（无头下 recorder 停止滞后），须先截取
    rt0_t, rt0_v = d.get("/realTorque", ([], []))
    if len(rt0_t):
        t_lo, t_hi = float(min(rt0_t)), float(max(rt0_t))
        for k in list(d.keys()):
            t, v = d[k]
            if not len(t):
                continue
            tarr = np.asarray(t, dtype=float)
            m = (tarr >= t_lo) & (tarr <= t_hi)
            d[k] = (tarr[m], [v[i] for i in np.flatnonzero(m)])
        lines.append(f"\n活跃窗截取：[{t_lo:.2f}, {t_hi:.2f}] s（/realTorque 跨度），各话题按此对齐")

    gt_t, gt_v = d["/ground_truth/state"]
    fc_t, fc_v = d["/contactForce"]
    jt_t, jt_v = d["/jointsPosVel"]
    tt_t, tt_v = d["/targetTorque"]
    ci_t, ci_v = d["/controlInput"]
    cf_t, cf_v = d["/cmd_contactFlag"]
    fv_t, fv_v = d["/foot_vel_estimate"]
    if len(fc_t) == 0:
        lines.append("无 /contactForce（未补记录制）——本 run 不适用")
        _write(a.out, lines)
        return

    fc = flat(fc_v)                      # N x 12
    tt = flat(tt_v)[:, :12]
    jv = flat(jt_v)                      # N x 24（12 pos + 12 vel）
    gt_pos = np.array([r[0] for r in gt_v])
    gt_quat = np.array([r[1] for r in gt_v])   # x,y,z,w
    gt_vlin = np.array([r[2] for r in gt_v])
    gt_w = np.array([r[3] for r in gt_v])

    # ---- ① 摩擦锥利用率 ----
    util = []
    for k in range(len(fc)):
        for i in range(4):
            f = fc[k, 3 * i:3 * i + 3]
            fz = f[2]
            if fz > 1.0:
                util.append(np.linalg.norm(f[:2]) / (a.mu * fz))
    util = np.array(util)
    lines.append("\n## ① 摩擦锥利用率（|f_xy|/(μ f_z)，f_z>1 N 样本）")
    if len(util):
        lines.append(f"样本 {len(util)}，mean {util.mean():.3f}，p95 {np.percentile(util,95):.3f}，"
                     f"max {util.max():.3f}，利用率>0.9 占比 {(util>0.9).mean()*100:.3f}%")
    else:
        lines.append("无有效接触力样本")

    # ---- ② s_c 代理：计划支撑段支撑点速度 ----
    if len(fv_t):
        fv = flat(fv_v)
        cf = flat(cf_v)
        n = min(len(fv), len(cf))
        # 每点速度范数（foot_vel 12 列 = 4 点 x 3 或 8 列；按列数自适应）
        npt = fv.shape[1] // 3
        foot_of = [0, 1, 0, 1]   # 接触点 [L_toe,R_toe,L_heel,R_heel] -> 左右足
        sv = []
        for k in range(n):
            for i in range(min(npt, 4)):
                if cf.shape[1] >= 2 and cf[k, foot_of[i]] > 0.5:   # 计划支撑
                    sv.append(np.linalg.norm(fv[k, 3*i:3*i+3]))
        sv = np.array(sv)
        lines.append("\n## ② s_c 支撑约束违反代理（计划支撑段支撑点速度）")
        if len(sv):
            lines.append(f"样本 {len(sv)}，median {np.median(sv):.4f} m/s，p95 {np.percentile(sv,95):.4f}，max {sv.max():.4f}")
        else:
            lines.append("无支撑段样本")

    # ---- MuJoCo 残差与预测 ----
    model = mujoco.MjModel.from_xml_path(MJCF)
    data = mujoco.MjData(model)
    gids = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, g) for g in GEOMS]
    bid = model.geom_bodyid[gids[0]]

    # 时间对齐：以 jointsPosVel 为基（500Hz），各序列最近邻
    def align(src_t, src, dst_t):
        src_t = np.asarray(src_t, dtype=float)
        idx = np.searchsorted(src_t, dst_t)
        idx = np.clip(idx, 1, len(src_t) - 1)
        left = np.abs(src_t[idx - 1] - dst_t) <= np.abs(src_t[idx] - dst_t)
        idx = np.where(left, idx - 1, idx)
        return src[idx]

    base_t = jt_t
    fcA = align(fc_t, fc, base_t)
    gtA_pos = align(np.array(gt_t), gt_pos, base_t)
    gtA_quat = align(np.array(gt_t), gt_quat, base_t)
    gtA_vlin = align(np.array(gt_t), gt_vlin, base_t)
    gtA_w = align(np.array(gt_t), gt_w, base_t)
    ttA = align(tt_t, tt, base_t)

    def state_at(k):
        q = np.zeros(model.nq)
        q[:3] = gtA_pos[k]
        x, y, z, w = gtA_quat[k]
        q[3:7] = [w, x, y, z]
        q[7:] = jv[k, :12]
        v = np.zeros(model.nv)
        v[:3] = gtA_vlin[k]
        v[3:6] = gtA_w[k]
        v[6:] = jv[k, 12:24]
        return q, v

    # 采样序列（子采样）+ qacc 数值微分
    ks = list(range(5, len(base_t) - 5, a.sub))
    if len(ks) < 10:
        lines.append("\n（样本不足，跳过残差与预测统计）")
        _write(a.out, lines)
        return
    vs = []
    for k in ks:
        _, v = state_at(k)
        vs.append(v)
    vs = np.array(vs)
    tk = np.array(base_t)[ks]
    # 速度先做 21 点滑动平均再数值微分，压 qacc 噪声
    from scipy.ndimage import uniform_filter1d
    vs_s = uniform_filter1d(vs, size=21, axis=0, mode="nearest")
    qacc = np.gradient(vs_s, tk, axis=0)
    ciA = align(np.array(ci_t), flat(ci_v)[:, :12], base_t) if len(ci_t) else None

    # ---- ③ (5.10) 残差 ----
    res_n, ref_n, res_ctrl, blk = [], [], [], []
    for j, k in enumerate(ks):
        q, v = state_at(k)
        data.qpos[:] = q
        data.qvel[:] = v
        mujoco.mj_forward(model, data)   # 几何量（会重算 qacc，故须在其后覆盖）
        data.qacc[:] = qacc[j]
        rne = np.zeros(model.nv)
        mujoco.mj_rne(model, data, 1, rne)   # M q̈ + h
        rhs = np.zeros(model.nv)
        rhs[6:] += ttA[k]                  # S^T τ_j
        f = fcA[k]
        for i in range(4):
            p = data.geom_xpos[gids[i]]
            jacp = np.zeros((3, model.nv))
            jacr = np.zeros((3, model.nv))
            mujoco.mj_jac(model, data, jacp, jacr, p, bid)
            rhs += jacp.T @ f[3*i:3*i+3]   # J_i^T f_i
        r = rne - rhs
        res_n.append(np.linalg.norm(r))
        ref_n.append(np.linalg.norm(rne))
        blk.append((np.linalg.norm(r[:3]), np.linalg.norm(r[3:6]), np.linalg.norm(r[6:])))
        if ciA is not None:
            rhs2 = np.zeros(model.nv)
            rhs2[6:] += ciA[k]
            for i in range(4):
                jacp = np.zeros((3, model.nv))
                jacr = np.zeros((3, model.nv))
                mujoco.mj_jac(model, data, jacp, jacr, data.geom_xpos[gids[i]], bid)
                rhs2 += jacp.T @ f[3*i:3*i+3]
            res_ctrl.append(np.linalg.norm(rne - rhs2))
    res_n, ref_n = np.array(res_n), np.array(ref_n)
    rel = res_n / np.maximum(ref_n, 1e-6)
    lines.append("\n## ③ (5.10) 浮动基EOM残差（M q̈+h 对账 S^T τ + Σ J^T f）")
    lines.append(f"样本 {len(ks)}，指令口径残差 median {np.median(res_n):.2f} N，p95 {np.percentile(res_n,95):.2f}，"
                 f"相对量 median {np.median(rel):.4f}，p95 {np.percentile(rel,95):.4f}")
    if res_ctrl:
        rc2 = np.array(res_ctrl)
        lines.append(f"实现口径（τ=controlInput，含PD）残差 median {np.median(rc2):.2f}，p95 {np.percentile(rc2,95):.2f}"
                     f"（两口径之差即PD补偿与限幅的贡献）")
    if blk:
        b = np.array(blk)
        lines.append(f"分量拆分：基座力(N) median {np.median(b[:,0]):.2f}，基座矩(N·m) median {np.median(b[:,1]):.2f}，"
                     f"关节(N·m) median {np.median(b[:,2]):.2f}")

    # ---- ④ (4.13) 预测偏差 ----
    m = float(model.body_mass.sum())
    def com_state(k):
        q, v = state_at(k)
        data.qpos[:] = q
        data.qvel[:] = v
        mujoco.mj_forward(model, data)
        com = (data.subtree_com[bid] if hasattr(data, 'subtree_com') else None)
        rc = np.sum(model.body_mass[:, None] * data.xipos, axis=0) / m
        return rc
    H = [1, 3, 5, 8, 10]
    errs = {h: [] for h in H}
    gvec = np.array([0, 0, -9.81])
    # I_b 取首个样本的复合惯量（常值假设）
    q0, v0 = state_at(ks[0])
    data.qpos[:] = q0
    data.qvel[:] = v0
    mujoco.mj_forward(model, data)
    I_b = data.cinert[bid][:9].reshape(3, 3) if model.nbody > bid else np.eye(3)
    dtm = 0.015
    for j, k in enumerate(ks[:-12]):
        rc0 = com_state(k)
        v0_ = gtA_vlin[k]
        w0_ = gtA_w[k]
        ypr = R.from_quat([*gtA_quat[k][[0, 1, 2]], gtA_quat[k][3]]).as_euler('xyz')  # x,y,z,w
        # (4.13) 积分（显式欧拉，步长 dtm）
        p_ts = [data.geom_xpos[gids[i]].copy() for i in range(4)]
        # 逐个 horizon 独立积分
        for h in H:
            rc_h, vc_h, w_h = rc0.copy(), v0_.copy(), w0_.copy()
            for s in range(h):
                fsum = np.zeros(3)
                tsum = np.zeros(3)
                f = fcA[k + s]
                for i in range(4):
                    fi = f[3*i:3*i+3]
                    fsum += fi
                    tsum += np.cross(p_ts[i] - rc_h, fi)
                vc_h = vc_h + (fsum / m + gvec) * dtm
                rc_h = rc_h + vc_h * dtm
                w_h = w_h + np.linalg.solve(I_b, tsum) * dtm
            kh = int(np.searchsorted(base_t, base_t[k] + h * dtm))
            if kh >= len(base_t):
                continue
            rc_real = com_state(kh)
            errs[h].append(float(np.linalg.norm(rc_h - rc_real)))
    lines.append("\n## ④ (4.13) 质心动力学预测偏差（位置范数，模型步长Δt=15 ms）")
    for h in H:
        e = np.array(errs[h])
        if len(e):
            lines.append(f"h={h}（{h*0.015:.3f} s）: median {np.median(e):.4f} m，p95 {np.percentile(e,95):.4f} m")

    # ---- ⑤ B4：力矩误差峰值时刻的 targetPos 跳变 ----
    tp_t, tp_v = d["/targetPos"]
    if len(tp_t):
        tp_t = np.asarray(tp_t, dtype=float)
        tp = flat(tp_v)[:, :12]
        rt_t, rt_v = d["/realTorque"]
        if len(rt_t):
            rt = align(np.array(rt_t), flat(rt_v)[:, :12], np.array(tt_t))
            err = np.abs(tt - rt).max(axis=1)
            top = np.argsort(-err)[:5]
            lines.append("\n## ⑤ B4 力矩误差峰值时刻的指令跳变核查")
            for k in top:
                t0 = tt_t[k]
                m50 = (tp_t > t0 - 0.05) & (tp_t < t0 + 0.05)
                if m50.sum() > 2:
                    seg = tp[m50]
                    jump = float(np.abs(np.diff(seg, axis=0)).max())
                else:
                    jump = float("nan")
                lines.append(f"t={t0 - tt_t[0]:.3f}s 误差峰值 {err[k]:.1f} N·m，"
                             f"±50ms 内 targetPos 最大步跳 {jump:.3f} rad")
    _write(a.out, lines)


def _write(out, lines):
    txt = "\n".join(lines) + "\n"
    if out:
        os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)
        with open(out, "w") as f:
            f.write(txt)
    print(txt)


if __name__ == "__main__":
    main()
