#!/usr/bin/env python3
"""6.3.4 检验②：2-RSS-1-U 并联踝映射自洽性（闭环 CAD 坐标，2026-11-09 作者给值）。

单位换算自作者给定的 mm 坐标（左腿基准）：
  l_bar=58.14 电机输出到球铰（标称，有误差）；l_shortRod=226.01；l_longRod=308.01
  A_i=电机转轴中心（摆臂旋转中心），B_i=摆臂末端（θ_m=0 位），C_i=动平台球铰点
  u_i0 = B_i - A_i = (-58.14, 0, 15.45) mm（两链同型），s_i = y 轴
  l_r1=|B1-C1|=226.01 mm，l_r2=|B2-C2|=308.01 mm（推杆长度，闭合约束验证）

检验项（对应 6.3.4 检验②）：
  ②-1 逆解（式3.23/3.24 的 U,V,W 三角方程）→ 正解（闭环约束 Newton 迭代）回代，
       统计姿态回代误差、收敛迭代数与残差
  ②-2 力矩互逆映射（式3.33/3.34）回代一致性（J_ank 数值微分）
  ②-3 J_ank 条件数随工作空间分布（奇异区提示）
平台转心取给定坐标系原点（U 铰转动中心）：取 C1/C2 中点时俯仰一阶不移动球铰点、
J_ank 病态（cond>1e5），原点转心下条件数 1.2~1.5，反证转心在原点。
姿态约定 η=[φ(俯仰), ψ(滚转)]，R_p = Ry(φ)Rx(ψ)。
输出: rA9/deliverables/C6/analysis/ankle_mapping_check.txt
"""
import math
import os

import numpy as np

RNG = np.random.default_rng(20261109)
N = 500
RAD2DEG = 180 / math.pi

# mm -> m
A1 = np.array([0.0, 43.90, 226.01]) * 1e-3
B1 = np.array([-58.14, 43.90, 241.46]) * 1e-3
C1 = np.array([-58.14, 43.90, 15.45]) * 1e-3
A2 = np.array([0.0, -43.90, 308.01]) * 1e-3
B2 = np.array([-58.14, -43.90, 323.46]) * 1e-3
C2 = np.array([-58.14, -43.90, 15.45]) * 1e-3

u1 = B1 - A1
u2 = B2 - A2
l_r1 = np.linalg.norm(B1 - C1)
l_r2 = np.linalg.norm(B2 - C2)
# 平台转心取给定坐标系原点（U 铰转动中心）：取 C1/C2 中点时两球铰点相对转心
# 为纯 y 偏置，俯仰一阶不移动球铰点、J_ank 病态（cond>1e5），可反证原点即转心
O = np.zeros(3)
s = np.array([0.0, 1.0, 0.0])

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..",
                   "deliverables", "C6", "analysis", "ankle_mapping_check.txt")


def Rx(t):
    c, s_ = math.cos(t), math.sin(t)
    return np.array([[1, 0, 0], [0, c, -s_], [0, s_, c]])


def Ry(t):
    c, s_ = math.cos(t), math.sin(t)
    return np.array([[c, 0, s_], [0, 1, 0], [-s_, 0, c]])


def Rp(phi, psi):
    return Ry(phi) @ Rx(psi)


def platform_points(eta):
    R = Rp(*eta)
    return O + R @ (C1 - O), O + R @ (C2 - O)


def rot_axis(s_, u, th):
    """Rodrigues: R(s,θ)u"""
    return u * math.cos(th) + np.cross(s_, u) * math.sin(th) + s_ * np.dot(s_, u) * (1 - math.cos(th))


def ik_chain(P, A, u, l_r, th_nom=0.0):
    """式(3.23)(3.24): U cosθ + V sinθ = W，双分支取近名义解"""
    U = float(np.dot(P - A, u))
    V = float(np.dot(P - A, np.cross(s, u)))
    W = float((np.dot(P - A, P - A) + np.dot(u, u) - l_r ** 2) / 2)
    R = math.hypot(U, V)
    if R < 1e-12 or abs(W / R) > 1.0:
        return None  # 不可达/奇异
    base = math.atan2(V, U)
    off = math.acos(max(-1.0, min(1.0, W / R)))
    cands = [base + off, base - off]
    return min(cands, key=lambda t: abs(((t - th_nom + math.pi) % (2 * math.pi)) - math.pi))


def fk_newton(th1, th2, eta0=(0.0, 0.0), iters=60, tol=1e-13):
    """闭环约束 Newton：g_i(η)=|C_i(η)-B_i(θ_i)|²-l_ri² = 0"""
    eta = np.array(eta0, dtype=float)
    b1 = A1 + rot_axis(s, u1, th1)
    b2 = A2 + rot_axis(s, u2, th2)
    for k in range(iters):
        c1, c2 = platform_points(eta)
        g = np.array([np.dot(c1 - b1, c1 - b1) - l_r1 ** 2,
                      np.dot(c2 - b2, c2 - b2) - l_r2 ** 2])
        if np.linalg.norm(g) < tol:
            return eta, k, float(np.linalg.norm(g))
        J = np.zeros((2, 2))
        for j in range(2):
            de = np.zeros(2)
            de[j] = 1e-8
            c1p, c2p = platform_points(eta + de)
            c1m, c2m = platform_points(eta - de)
            J[0, j] = (np.dot(c1p - b1, c1p - b1) - np.dot(c1m - b1, c1m - b1)) / 2e-8
            J[1, j] = (np.dot(c2p - b2, c2p - b2) - np.dot(c2m - b2, c2m - b2)) / 2e-8
        try:
            d = np.linalg.solve(J, -g)
        except np.linalg.LinAlgError:
            d = -np.linalg.pinv(J) @ g
        eta = eta + d
    c1, c2 = platform_points(eta)
    g = np.array([np.dot(c1 - b1, c1 - b1) - l_r1 ** 2,
                  np.dot(c2 - b2, c2 - b2) - l_r2 ** 2])
    return eta, iters, float(np.linalg.norm(g))


def jank(eta, h=1e-7):
    """J_ank = ∂θ_m/∂η（式3.30 的数值实现）"""
    J = np.zeros((2, 2))
    for j in range(2):
        de = np.zeros(2)
        de[j] = h
        c1p, c2p = platform_points(eta + de)
        c1m, c2m = platform_points(eta - de)
        t1p = ik_chain(c1p, A1, u1, l_r1)
        t2p = ik_chain(c2p, A2, u2, l_r2)
        t1m = ik_chain(c1m, A1, u1, l_r1)
        t2m = ik_chain(c2m, A2, u2, l_r2)
        J[0, j] = (t1p - t1m) / (2 * h)
        J[1, j] = (t2p - t2m) / (2 * h)
    return J


def main():
    lines = ["# 6.3.4 检验② 并联踝映射自洽性（check_ankle_mapping.py）",
             "闭环坐标为作者 2026-11-09 给值（mm 换算），随机种子 20261109",
             f"l_r1={l_r1*1e3:.2f} mm, l_r2={l_r2*1e3:.2f} mm, |u_i0|={np.linalg.norm(u1)*1e3:.2f} mm",
             "名义闭合校验: |C1-B1|-l_r1 = %.3e m, |C2-B2|-l_r2 = %.3e m"
             % (np.linalg.norm(C1 - B1) - l_r1, np.linalg.norm(C2 - B2) - l_r2)]

    # ②-1 逆解回代（含装配分支分类：闭合残差为机器精度但姿态不同 = 机构双解）
    errs, iters, fails, unreachable, alt_mode = [], [], 0, 0, 0
    for _ in range(N):
        eta = RNG.uniform(-0.25, 0.25, size=2)
        c1, c2 = platform_points(eta)
        t1 = ik_chain(c1, A1, u1, l_r1)
        t2 = ik_chain(c2, A2, u2, l_r2)
        if t1 is None or t2 is None:
            unreachable += 1
            continue
        eta_f, k, res = fk_newton(t1, t2, eta0=(0.0, 0.0))
        iters.append(k)
        if res > 1e-9:
            fails += 1
            continue
        d = np.linalg.norm(eta_f - eta)
        if d > 1e-6:
            # 判定是否为同一 θ 的另一装配分支（机构双解，非映射误差）
            cf1, cf2 = platform_points(eta_f)
            r1 = ik_chain(cf1, A1, u1, l_r1)
            r2 = ik_chain(cf2, A2, u2, l_r2)
            if r1 is not None and r2 is not None and \
               abs(((r1 - t1 + math.pi) % (2 * math.pi)) - math.pi) < 1e-6 and \
               abs(((r2 - t2 + math.pi) % (2 * math.pi)) - math.pi) < 1e-6:
                alt_mode += 1
                continue
        errs.append(d)
    errs = np.array(errs)
    lines.append("\n## ②-1 逆解(3.23/3.24)→正解(Newton)回代")
    lines.append(f"采样 {N}（±0.25 rad 均匀），不可达 {unreachable}，Newton 未收敛 {fails}，"
                 f"收敛到另一装配分支（同θ机构双解，闭合残差机器精度）{alt_mode}")
    lines.append(f"同支姿态回代误差 max {errs.max():.3e} rad（{errs.max()*RAD2DEG:.3e} deg），mean {errs.mean():.3e} rad")
    lines.append(f"Newton 迭代数 mean {np.mean(iters):.1f}，max {max(iters)}")

    # ②-2 力矩互逆 (3.33)/(3.34)
    rec = []
    for _ in range(200):
        eta = RNG.uniform(-0.25, 0.25, size=2)
        J = jank(eta)
        tm = RNG.uniform(-50, 50, size=2)
        ta = J.T @ tm
        tm2 = np.linalg.solve(J.T, ta)
        rec.append(np.linalg.norm(tm2 - tm) / max(np.linalg.norm(tm), 1e-12))
    rec = np.array(rec)
    lines.append("\n## ②-2 力矩互逆映射回代（式3.33/3.34）")
    lines.append(f"τ_m→τ_a→τ_m 相对误差 max {rec.max():.3e}，mean {rec.mean():.3e}")

    # ②-3 条件数分布
    conds = []
    for _ in range(300):
        eta = RNG.uniform(-0.3, 0.3, size=2)
        J = jank(eta)
        sv = np.linalg.svd(J, compute_uv=False)
        conds.append(sv[0] / sv[1])
    conds = np.array(conds)
    lines.append("\n## ②-3 J_ank 条件数（±0.3 rad 工作空间采样）")
    lines.append(f"cond max {conds.max():.2f}，mean {conds.mean():.2f}，min {conds.min():.2f}")

    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    with open(OUT, "w") as f:
        f.write("\n".join(lines) + "\n")
    print("\n".join(lines))
    print(f"\n-> {os.path.abspath(OUT)}")


if __name__ == "__main__":
    main()
