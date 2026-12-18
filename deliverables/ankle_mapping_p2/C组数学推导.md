# C 组：反馈感知电机约束的仿射推导（P3）

日期：2026-12-18。依据：论文第 5 章（PD 伺服与前馈结构）、humanoidController.cpp、humanoid_sim.py（源码行号见下）。
结论：**PD 反馈力矩可写成 QP 决策变量的仿射函数**，C 组约束保持 42 维决策变量与 8 行新增不等式。

## 1. 反馈链的源码事实

| 事实 | 出处 |
|---|---|
| WBC 解 $z$ 的关节加速度块 $x_a = z.\mathrm{segment}(6,12)$ | humanoidController.cpp:235 `x.segment(6, jointNum_)` |
| 位置参考积分 $\mathrm{posDes} = q_{ref} + \tfrac12 x_a\,dt^2 + b$（$b$=joint_pos_bias） | humanoidController.cpp:243-248、281 |
| 速度参考积分 $\mathrm{velDes} = v_{ref} + x_a\,dt$ | humanoidController.cpp:245 |
| $q_{ref}, v_{ref}$ 来自 MPC 策略评估（求解前已知，不含 $z$） | humanoidController.cpp:223-224 evaluatePolicy |
| 合成输入 $\mathrm{ctrl} = \tau_{ff} + K_p\odot(\mathrm{posDes}-q) + K_d\odot(\mathrm{velDes}-\dot q)$ | humanoid_sim.py:243 |
| $\tau_{ff}$ = WBC 解力矩块 $z.\mathrm{tail}(12)$，逐周期发布 /targetTorque | humanoidController.cpp:234、284-301 |
| $K_p,K_d$ 逐关节常值（task_.info KpGains/KdGains，本周期已知） | humanoidController.cpp:50-53、346-356 |
| 实测 $q,\dot q$ 在物理步（1 ms）更新 | humanoid_sim.py（physics loop） |

## 2. 仿射分解

对踝关节 $i \in \{p,r\}$（每侧俯仰/滚转两轴）：

$$
\tau_{\mathrm{comp},i}
= \tau_{\mathrm{ff},i} + K_{p,i}\big(q_{\mathrm{ref},i} + \tfrac12 x_{a,i}dt^2 + b_i - q_i\big)
  + K_{d,i}\big(v_{\mathrm{ref},i} + x_{a,i}dt - \dot q_i\big)
$$

整理为

$$
\tau_{\mathrm{comp}} = \underbrace{S_\tau z}_{\text{前馈}} + \underbrace{\mathrm{PD}_0}_{\text{求解前已知}} + \underbrace{\Gamma\, S_a z}_{\text{反馈的 }z\text{ 依赖}}
$$

其中（逐轴对角）

$$
\mathrm{PD}_{0,i} = K_{p,i}(q_{\mathrm{ref},i}+b_i-q_i) + K_{d,i}(v_{\mathrm{ref},i}-\dot q_i),
\qquad
\Gamma_{ii} = \tfrac12 K_{p,i}\,dt^2 + K_{d,i}\,dt
$$

$S_\tau$：提取踝俯仰/滚转**力矩**列（左 34/35、右 40/41）；$S_a$：提取踝俯仰/滚转**关节加速度**列（左 10/11、右 16/17，列 = 6+关节序）。
$\mathrm{PD}_0$ 与 $\Gamma$ 在求解前完全已知（$q,\dot q$ 取本周期实测，$q_{\mathrm{ref}},v_{\mathrm{ref}}$ 取 MPC 策略，$K_p,K_d,dt,b$ 为已知常值）。

**数值量级**（$dt = 2\ \mathrm{ms}$，$K_p = 5.0/2.8$、$K_d = 0.15/0.05$）：
$\Gamma_{pp} = 3.10\times10^{-4}\ \mathrm{s}$、$\Gamma_{rr} = 1.06\times10^{-4}\ \mathrm{s}$ —— $z$ 依赖项小但非零；$\mathrm{PD}_0$ 是主导反馈项。

## 3. C 组约束矩阵

每侧 4 行、双侧 8 行（与 B 组行数相同），界随 $\mathrm{PD}_0$ 平移：

$$
\begin{bmatrix} B_a (S_\tau + \Gamma S_a) \\ -B_a (S_\tau + \Gamma S_a) \end{bmatrix} z
\le
\begin{bmatrix} \tau_{pk} - B_a \mathrm{PD}_0 \\ \tau_{pk} + B_a \mathrm{PD}_0 \end{bmatrix},
\qquad B_a = J_a(\eta)^{-T}
$$

- 决策变量 42 维不变；非零列 = 力矩列 34/35/40/41 + 加速度列 10/11/16/17（共 8 列）；
- $\Gamma = 0$ 或 $\mathrm{PD}_0 = 0$ 时**精确退化为 B 组**（单元测试 ⑩ 验证）；
- 实现：`assembleAnkleRows(..., gamma, pd0)`（AnkleMotorConstraint.cpp），`useFeedbackInQp` 配置切换 B/C。

## 4. 控制器预测合成力矩 vs 物理步实际合成力矩

控制器在周期 $t_k$ 以实测 $q_k,\dot q_k$ 预测 $\tau_{\mathrm{comp}}$；仿真实体在 $t_k + j\Delta t$（$\Delta t = 1$ ms，$j = 0,1$，每控制周期 2 个物理步）执行

$$
\tau_{\mathrm{comp}}^{\mathrm{act}}(t_k{+}j\Delta t)
= \tau_{\mathrm{ff}} + K_p\odot\big(q_{\mathrm{ref}} + \tfrac12 x_a dt^2 - q(t_k{+}j\Delta t)\big)
  + K_d\odot\big(v_{\mathrm{ref}} + x_a dt - \dot q(t_k{+}j\Delta t)\big)
$$

差值

$$
\Delta\tau = \tau_{\mathrm{comp}}^{\mathrm{act}} - \tau_{\mathrm{comp}}^{\mathrm{pred}}
= -K_p\odot\big(q(t_k{+}j\Delta t) - q_k\big) - K_d\odot\big(\dot q(t_k{+}j\Delta t) - \dot q_k\big)
$$

即**测量时点差驱动的 PD 项**，不含 $z$ 的不确定性（$\tau_{\mathrm{ff}}$ 在周期内保持）。量级估计：踝轴 $K_p = 5$ N·m/rad，$|\Delta q| \le \dot q_{\max}\Delta t$；若 $|\dot q| \le 5$ rad/s、$\Delta t = 1$ ms，则 $|\Delta\tau_p| \le 0.025$ N·m —— 远小于 112 N·m 界；滚转更小。实验测量见 feedback_compare.md（预测 vs 实际）。

附加不确定性来源（不破坏仿射性，但影响预测精度）：
1. **周期抖动**：$dt$ 取 `period.seconds()` 实测值，与名义 2 ms 有偏差——仿射式仍成立（$dt$ 已知）；
2. **超时保持对照**（WBC_HOLD_ON_OVERRUN）：该实验路径沿用上一周期指令，预测对应旧 $z$，需单列；
3. **执行器钳制**：实际合成超过 MuJoCo 两层钳制（踝 ±200 N·m）时 $\tau_{\mathrm{real}} \ne \tau_{\mathrm{comp}}$，属执行层，不影响 QP 约束语义；
4. **回退旧解周期**：$z$ 取旧解，$x_a$ 亦为旧值，预测与实际的差按上式仍成立（同周期内 $\tau_{\mathrm{ff}}$ 一致）。

## 5. 结论与适用边界

1. **仿射推导成立**（严格等式，非近似）：反馈项对决策变量仿射，C 组可用线性不等式实现，无需增维。
2. C 组约束的是**预测合成力矩**；实际合成因测量时点差有微小偏差（上式 $\Delta\tau$），量级 10⁻² N·m 级，实验对照见 feedback_compare。
3. 适用前提：增益逐关节常值（源码成立）；若未来改为状态相关增益或加入滤波器，$\Gamma$ 不再是常对角阵，需重新推导（滤波器会引入跨周期状态）。
4. $\mathrm{PD}_0$ 计算使用本周期实测 $q,\dot q$；**求解后**本周期内姿态继续演化，这是预测误差的主要来源，也是 C 组只能"限前馈+预测反馈"的固有边界。
