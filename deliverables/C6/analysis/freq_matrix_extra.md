# 调频矩阵补算：足端 RMSE / 力矩变化率 / 工况 B 过渡指标

脚本: scripts/analyze_freq_extra.py（数据源 63 run bag）

## 按 (配置, 工况) 聚合 mean±std

| 配置 | 工况 | 足端RMSE_xy(m) | dτ/dt RMS | dτ/dt P95 | dτ/dt max |
|---|---|---|---|---|---|
| M1 | A | NA | NA | NA | NA |
| M1 | B | NA | NA | NA | NA |
| M1 | C | NA | NA | NA | NA |
| M2 | A | NA | NA | NA | NA |
| M2 | B | NA | NA | NA | NA |
| M2 | C | NA | NA | NA | NA |
| B | A | 0.0588±0.0000 | 488.1000±0.0000 | 274.7000±0.0000 | 20091.2000±0.0000 |
| B | B | NA | NA | NA | NA |
| B | C | NA | NA | NA | NA |
| M4 | A | NA | NA | NA | NA |
| M4 | B | NA | NA | NA | NA |
| M4 | C | NA | NA | NA | NA |
| W1 | A | NA | NA | NA | NA |
| W1 | B | NA | NA | NA | NA |
| W1 | C | NA | NA | NA | NA |
| W2 | A | NA | NA | NA | NA |
| W2 | B | NA | NA | NA | NA |
| W2 | C | NA | NA | NA | NA |
| W4 | A | NA | NA | NA | NA |
| W4 | B | NA | NA | NA | NA |
| W4 | C | NA | NA | NA | NA |

## 工况 B 过渡指标（逐 run）

| run |
|---|

## 口径

- 足端 RMSE_xy：MuJoCo 正解（/ground_truth/state 为 IMU site 位姿，按 MJCF 偏置 (-0.3605,0,-0.133) 反推浮动基 + /jointsPosVel 前 12 位）对 /humanoid/desiredFeetTrajectory 规划位置，水平距离、时间最近邻；窗口=steady window。
- ⚠️ 发布端 topic 与接触序错位（HumanoidVisualizer.cpp:80-83）：'LHEEL' 实为右脚尖、'RTOE' 实为左脚跟，本脚本已按 FK 并排对比重映射（差 <5 cm）。
- desire z 为常值 0.13（参考足端高度约定），与 MJCF site z 不同源：foot_z_bias 只记均值偏差，不入 RMSE。
- marker 位置在 points[0]（pose.position 恒 0），为参考轨迹单点。
- fk_sanity 的 toe_z_min 近 0 为正解/关节序自洽佐证（支撑期足端贴地）。
- 力矩变化率：/targetTorque 统一 100 Hz 重采样后 |dτ/dt|，跨 12 关节合并。
- 工况 B：调节时间=进入 ±0.02 m/s 带并保持 0.5 s；超调=阶跃方向超出目标峰值；rmse3s=阶跃后 3 s 窗。
