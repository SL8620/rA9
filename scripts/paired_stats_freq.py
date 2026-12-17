#!/usr/bin/env python3
"""调频矩阵配对统计：按 (配置, 工况) 聚合 n=3，并对基线 B 做逐 rep 配对差值。

读 deliverables/C6/analysis/freq_matrix_summary.csv（analyze_matrix_freq.py 产出），
输出 freq_matrix_paired.md。

口径（论文计划书）：
- 逐次报告 + 配对差值；恢复时间只对恢复样本统计
- 确定性重复：运动指标 rep 间可能同值（仿真无随机种子），耗时波动来自墙钟——
  运动类指标的 n=3 不作独立样本推断，仅作一致性核对
"""
import csv
import math
import os
from collections import defaultdict

RA9 = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CSV_IN = os.path.join(RA9, "deliverables/C6/analysis/freq_matrix_summary.csv")
MD_OUT = os.path.join(RA9, "deliverables/C6/analysis/freq_matrix_paired.md")

METRICS = ["vx_rmse", "agree_pct", "switch_err_ms", "torque_rms",
           "mpc_mean", "mpc_p99", "mpc_max", "mpc_over",
           "wbc_mean", "wbc_p99", "wbc_max", "wbc_over",
           "dphi_max", "dy_max", "t_rec_att", "hiproll_peak"]
CFG_ORDER = ["M1", "M2", "B", "M4", "W1", "W2", "W4"]
BASE = "B"


def f(v):
    try:
        return float(v) if math.isfinite(float(v)) else None
    except (TypeError, ValueError):
        return None


def mean_std(xs):
    xs = [x for x in xs if x is not None]
    if not xs:
        return None, None, 0
    m = sum(xs) / len(xs)
    s = (sum((x - m) ** 2 for x in xs) / (len(xs) - 1)) ** 0.5 if len(xs) > 1 else 0.0
    return m, s, len(xs)


def main():
    rows = list(csv.DictReader(open(CSV_IN)))
    groups = defaultdict(list)          # (cfg, cond) -> [row]
    for r in rows:
        if r["cfg"] not in CFG_ORDER or r["rep"] not in ("01","02","03") or r["status"] != "VALID":
            continue
        if r["cond"] == "C" and f(r["t_rec_att"]) is None:
            continue
        groups[(r["cfg"], r["cond"])].append(r)

    lines = ["# 调频矩阵配对统计", "",
             "数据源: freq_matrix_summary.csv（仅取主矩阵01至03，共63次，W2_C_03倒地，仅计入失败数）", "",
             "## 1. 按 (配置, 工况) 聚合：mean ± std（有效试次，括号内为数量）", ""]
    for cond in ["A", "B", "C"]:
        lines += [f"### 工况 {cond}", ""]
        lines.append("| 配置 | " + " | ".join(METRICS) + " |")
        lines.append("|" + "---|" * (len(METRICS) + 1))
        for cfg in CFG_ORDER:
            rs = groups.get((cfg, cond), [])
            cells = []
            for m in METRICS:
                mu, sd, n = mean_std([f(r.get(m)) for r in rs])
                cells.append("NA" if n == 0 else f"{mu:.3f}±{sd:.3f} ({n})")
            lines.append(f"| {cfg} | " + " | ".join(cells) + " |")
        lines.append("")

    lines += ["## 2. 对基线 B 的逐 rep 配对差值 Δ（同工况同 rep 相减）", ""]
    for cond in ["A", "B", "C"]:
        lines += [f"### 工况 {cond}", ""]
        lines.append("| 配置 | " + " | ".join(METRICS) + " |")
        lines.append("|" + "---|" * (len(METRICS) + 1))
        for cfg in CFG_ORDER:
            if cfg == BASE:
                continue
            cells = []
            for m in METRICS:
                deltas = []
                for rep in ("01", "02", "03"):
                    a = f(next((r.get(m) for r in groups.get((cfg, cond), [])
                                if r["rep"] == rep), None))
                    b = f(next((r.get(m) for r in groups.get((BASE, cond), [])
                                if r["rep"] == rep), None))
                    if a is not None and b is not None:
                        deltas.append(a - b)
                mu, sd, n = mean_std(deltas)
                cells.append("NA" if n == 0 else f"{mu:+.3f}±{sd:.3f} ({n})")
            lines.append(f"| {cfg} | " + " | ".join(cells) + " |")
        lines.append("")

    lines += ["## 3. 口径注记", "",
              "- 运动类指标（vx_rmse/agree/switch_err/τ RMS/dphi/…）在确定性仿真下 rep 间可能同值，"
              "n=3 不作独立样本推断，仅一致性核对；耗时类（MPC/WBC mean/p99/max/超预算率）rep 间为墙钟波动，可作波动分析。",
              "- t_rec_att 仅对恢复样本统计；未恢复 run 记 NA，另在恢复状态列计数。",
              "- WBC 调频 = 执行层整体调频（状态估计/策略评估/伺服指令同环），不单独归因伺服。",
              "- 已实机验证的配置仅 100/500（B），其余配置结论仅限仿真。"]
    with open(MD_OUT, "w", encoding="utf-8") as f_:
        f_.write("\n".join(lines) + "\n")
    print(f"[paired] -> {MD_OUT}")


if __name__ == "__main__":
    main()
