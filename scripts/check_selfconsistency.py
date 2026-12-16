#!/usr/bin/env python3
"""6.3.4 模型与映射自洽性检验模块（C6 论文补充交付）。

检验①（运动学回代，接受准则：位置 mm 量级、姿态 0.1° 量级）分三级执行：
  ①-1 式(3.7)-(3.12) 矢状面解析解的代数一致性（合成三角形目标 N 例）
  ①-2 表3.1/式(3.2)(3.3) MDH 链 vs 样机 URDF 逐连杆一致性（N 随机构型，
       校验 inv(T_urdf,i)·T_mdh,i 是否为常值，捕捉坐标/偏置错误）
  ①-3 全链正逆回代（解析初值 + 阻尼最小二乘迭代修正，即 3.3.2 节修正路径）
       在 N 个随机构型上统计足端位置/姿态回代误差
检验②（并联踝映射回代）：需表3.2 之外的 CAD 装配偏置（A_i/B_i/C_i/s_i/u_i0），
       缺参时记录跳过，不输出虚构数值。

输出: rA9/deliverables/C6/analysis/selfconsistency_check.txt
"""
import math
import os
import sys
import xml.etree.ElementTree as ET

import numpy as np

N_SAMPLES = 500
RNG = np.random.default_rng(20261109)

URDF = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src",
                    "humanoid_control", "humanoid_legged_description",
                    "urdf", "humanoid_legged_origin.urdf")
OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..",
                   "deliverables", "C6", "analysis", "selfconsistency_check.txt")

# ---- 表3.1 左腿 MDH 参数（式 3.2 约定）----
A = np.array([0.12750, 0.0, 0.0, 0.34000, 0.40000, 0.0])
ALPHA = np.array([np.pi / 2, -np.pi / 2, np.pi / 2, 0.0, 0.0, np.pi / 2])
D = np.array([0.04500, -0.11945, 0.0, 0.0, 0.0, 0.0])
DELTA = np.array([0.0, np.pi / 2, -np.pi / 2, 0.0, 0.0, 0.0])  # theta_i = q_i + Δ_i
L1, L2 = 0.34000, 0.40000  # a_3, a_4 大腿/小腿


def Rx(t):
    c, s = math.cos(t), math.sin(t)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def Ry(t):
    c, s = math.cos(t), math.sin(t)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def Rz(t):
    c, s = math.cos(t), math.sin(t)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def homo(R, p):
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = p
    return T


def mdh(a, alpha, d, theta):
    """式(3.2): T = Rx(alpha) Tx(a) Rz(theta) Tz(d)"""
    return homo(Rx(alpha), np.array([a, 0, 0])) @ homo(Rz(theta), np.array([0, 0, d]))


# ^B T_0: {0} 原点在 {B} 下方 0.097 m，x0 沿 {B} 的 Y、z0 沿 {B} 的 Z（绕 Z 转 +90°）
T_B0 = homo(np.eye(3), np.array([0.0, 0.0, -0.097])) @ homo(Rz(np.pi / 2), np.zeros(3))


def fk_mdh(q):
    T = T_B0
    for i in range(6):
        T = T @ mdh(A[i], ALPHA[i], D[i], q[i] + DELTA[i])
    return T


# ---- URDF 左腿链 ----
LEG_JOINTS = ["Hip_L_Roll_Joint", "Hip_L_Yaw_Joint", "Hip_L_Pitch_Joint",
              "Knee_L_Pitch_Joint", "Ankle_L_Pitch_Joint", "Ankle_L_Roll_Joint"]


def parse_urdf_chain(path):
    root = ET.parse(path).getroot()
    joints = {}
    for j in root.findall("joint"):
        o = j.find("origin")
        ax = j.find("axis")
        joints[j.get("name")] = dict(
            xyz=np.array([float(v) for v in (o.get("xyz") if o is not None else "0 0 0").split()]),
            rpy=np.array([float(v) for v in (o.get("rpy") if o is not None else "0 0 0").split()]),
            axis=np.array([float(v) for v in (ax.get("xyz") if ax is not None else "0 0 1").split()]),
            parent=j.find("parent").get("link"), child=j.find("child").get("link"))
    return joints


def rpy2R(rpy):
    r, p, y = rpy
    return Rz(y) @ Ry(p) @ Rx(r)


def axis_angle(axis, t):
    axis = axis / np.linalg.norm(axis)
    K = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    return np.eye(3) + math.sin(t) * K + (1 - math.cos(t)) * K @ K


def fk_urdf(joints, q):
    """返回各连杆（子link）在基座下的位姿列表（与 LEG_JOINTS 对应的 6 个子连杆）"""
    T = np.eye(4)
    out = []
    for name, qi in zip(LEG_JOINTS, q):
        j = joints[name]
        T = T @ homo(rpy2R(j["rpy"]), j["xyz"]) @ homo(axis_angle(j["axis"], qi), np.zeros(3))
        out.append(T.copy())
    return out


def rot_dist(R1, R2):
    c = (np.trace(R1.T @ R2) - 1) / 2
    return abs(math.acos(max(-1.0, min(1.0, c))))


# ---- ①-1 式(3.7)-(3.12) 矢状面解析解代数一致性 ----
def check_sagittal_formulas(n):
    """合成三角形目标验证式(3.7)-(3.12)：正向用独立几何推导
    （余弦定理 + delta=atan2(l2 sin q4, l1+l2 cos q4)），反向用论文公式的
    acos 形式，两侧独立推导互相回代，捕捉公式转录/符号/边角传递错误。"""
    pos_err = []
    ang_err = []
    out_of_domain = 0
    done = 0
    while done < n:
        q4 = RNG.uniform(0.15, 2.2)           # 膝屈曲
        r = math.sqrt(L1 ** 2 + L2 ** 2 + 2 * L1 * L2 * math.cos(q4))
        delta = math.atan2(L2 * math.sin(q4), L1 + L2 * math.cos(q4))
        # 式(3.10) 的 atan2 读数定义域为 beta∈(-pi/2,pi/2)（第二分量恒非负），
        # 域外目标不参与统计并单独计数
        lo = max(-1.2, -np.pi / 2 + 0.05 - delta)
        hi = min(1.2, np.pi / 2 - 0.05 - delta)
        if lo >= hi:
            out_of_domain += 1
            continue
        q3 = RNG.uniform(lo, hi)
        beta = q3 + delta                     # 髋-踝连线角
        done += 1
        # 目标向量按式(3.10) 的读数约定构造：-p'_x = r sin(beta)，横向分量 = r cos(beta)
        # 横向分量再随机拆分为 p'_y（非零侧向）与 p'_z，检验读数在 p'_y≠0 时的回代
        px = -r * math.sin(beta)
        pt = r * math.cos(beta)
        chi = RNG.uniform(0.15, np.pi / 2 - 0.15)
        py = pt * math.sin(chi)
        pz = pt * math.cos(chi)
        # ---- 论文公式组（3.9)-(3.11) ----
        r_s = math.hypot(px, math.hypot(py, pz))
        beta_s = math.atan2(-px, math.hypot(py, pz))
        c4 = (L1 ** 2 + L2 ** 2 - r_s ** 2) / (2 * L1 * L2)
        q4s = np.pi - math.acos(max(-1.0, min(1.0, c4)))
        c3 = (L1 ** 2 + r_s ** 2 - L2 ** 2) / (2 * L1 * r_s)
        q3s = beta_s - math.acos(max(-1.0, min(1.0, c3)))
        pos_err.append(abs(r_s - r))
        ang_err.append(max(abs((q3s + q4s) - (q3 + q4)), abs(q3s - q3), abs(q4s - q4)))
    return np.array(pos_err), np.array(ang_err), out_of_domain


# ---- ①-2 MDH vs URDF 逐连杆一致性 ----
def check_mdh_urdf(joints, n):
    # 校验 inv(T_urdf,i)·T_mdh,i 为常值：用线性矩阵度量（避免 acos 数值下限）
    base = None
    worst = np.zeros(6)
    for _ in range(n):
        q = RNG.uniform(-0.6, 0.6, size=6)
        T_u = fk_urdf(joints, q)
        T_m = T_B0.copy()
        Ds = []
        for i in range(6):
            T_m = T_m @ mdh(A[i], ALPHA[i], D[i], q[i] + DELTA[i])
            Ds.append(np.linalg.inv(T_u[i]) @ T_m)
        if base is None:
            base = Ds
            continue
        for i in range(6):
            worst[i] = max(worst[i], np.linalg.norm(Ds[i] - base[i]))
    return worst


# ---- ①-3 全链回代（解析初值 + 阻尼最小二乘）----
def pose_err(T1, T2):
    dp = T1[:3, 3] - T2[:3, 3]
    Re = T1[:3, :3] @ T2[:3, :3].T
    w = np.array([Re[2, 1] - Re[1, 2], Re[0, 2] - Re[2, 0], Re[1, 0] - Re[0, 1]]) / 2
    return np.concatenate([dp, w])


def ik_dls(q0, Td, iters=200, lam=1e-6):
    q = q0.copy()
    for _ in range(iters):
        e = pose_err(Td, fk_mdh(q))          # 目标相对当前位姿的误差
        if np.linalg.norm(e) < 1e-13:
            break
        J = np.zeros((6, 6))
        for j in range(6):
            dq = np.zeros(6)
            dq[j] = 1e-7
            J[:, j] = pose_err(fk_mdh(q + dq), fk_mdh(q - dq)) / 2e-7
        q = q + J.T @ np.linalg.solve(J @ J.T + lam ** 2 * np.eye(6), e)
    return q


def check_roundtrip(n):
    # 初值取真实构型邻域（±0.1 rad 噪声），对应控制周期间参考连续的迭代修正条件
    pos_errs, ang_errs = [], []
    fails = 0
    for _ in range(n):
        q0 = RNG.uniform(-0.5, 0.5, size=6)
        Td = fk_mdh(q0)
        qh = ik_dls(q0 + RNG.uniform(-0.1, 0.1, size=6), Td)
        Th = fk_mdh(qh)
        pe = np.linalg.norm(Th[:3, 3] - Td[:3, 3])
        if pe > 1e-6:
            fails += 1
        pos_errs.append(pe)
        ang_errs.append(rot_dist(Th[:3, :3], Td[:3, :3]))
    return np.array(pos_errs), np.array(ang_errs), fails


def main():
    joints = parse_urdf_chain(URDF)
    lines = []
    lines.append("# 6.3.4 模型与映射自洽性检验输出（check_selfconsistency.py）")
    lines.append(f"随机种子 20261109，每项 N={N_SAMPLES}")

    pe, ae, ood = check_sagittal_formulas(N_SAMPLES)
    lines.append("\n## ①-1 式(3.7)-(3.12) 矢状面解析解代数一致性")
    lines.append(f"位置残差 max {pe.max():.3e} m，均值 {pe.mean():.3e} m")
    lines.append(f"角度残差 max {ae.max():.3e} rad，均值 {ae.mean():.3e} rad")
    lines.append(f"式(3.10) 定义域外丢弃 {ood} 个采样（atan2 读数折叠，不参与统计）")

    worst = check_mdh_urdf(joints, N_SAMPLES)
    lines.append("\n## ①-2 表3.1/式(3.2)(3.3) MDH 链 vs URDF 逐连杆一致性")
    for i, w in enumerate(worst):
        lines.append(f"连杆{i+1} 常值偏移偏差 max {w:.3e}")
    lines.append(f"全链最大偏差 {worst.max():.3e}（应为机器精度量级，超差即存在坐标/偏置问题）")

    p3, a3, fails = check_roundtrip(N_SAMPLES)
    rad2deg = 180 / np.pi
    lines.append("\n## ①-3 全链正逆回代（迭代修正路径，初值取真实构型邻域±0.1 rad）")
    lines.append(f"足端位置误差 max {p3.max():.3e} m，mean {p3.mean():.3e} m")
    lines.append(f"足端姿态误差 max {a3.max()*rad2deg:.3e} deg，mean {a3.mean()*rad2deg:.3e} deg")
    lines.append(f"未收敛（位置误差>1e-6 m）个数 {fails}/{N_SAMPLES}")

    lines.append("\n## ② 并联踝映射回代")
    lines.append("SKIPPED：需表3.2 之外的 CAD 装配偏置（A_i/B_i/C_i/s_i/u_i0 实测值），")
    lines.append("URDF 将踝等效为开链 2R、不含闭环几何，缺参不输出数值。")

    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    with open(OUT, "w") as f:
        f.write("\n".join(lines) + "\n")
    print("\n".join(lines))
    print(f"\n-> {os.path.abspath(OUT)}")


if __name__ == "__main__":
    main()
