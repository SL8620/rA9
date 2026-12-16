#!/usr/bin/env python3
"""调频对照矩阵批量分析与汇总表。

对 experiments/sim_freq_<cfg>_<cond>_<rep>/ 逐 run 跑
analyze_walk.py（工况 A/B）或 analyze_push.py（工况 C），
汇总 STATUS 与关键指标成一张 markdown 表 + CSV。

用法:
  python3 scripts/analyze_matrix_freq.py            # 全部 sim_freq_* run
  python3 scripts/analyze_matrix_freq.py <run...>   # 指定 run 目录名
可选环境变量:
  FORCE=1  已有 analysis/summary.txt 也重算
"""
import csv
import os
import re
import subprocess
import sys

RA9 = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
EXPERIMENTS = os.path.join(RA9, "experiments")
OUT_MD = os.path.join(RA9, "deliverables/C6/analysis/freq_matrix_summary.md")
OUT_CSV = os.path.join(RA9, "deliverables/C6/analysis/freq_matrix_summary.csv")

CFG_ORDER = ["M1", "M2", "B", "M4", "W1", "W2", "W4"]
COND_ORDER = ["A", "B", "C"]


def run_analysis(run_dir):
    bag = os.path.join(run_dir, "bag")
    name = os.path.basename(run_dir)
    cond = name.split("_")[3] if len(name.split("_")) >= 4 else "A"
    # 接口注意：analyze_walk.py 吃 bag 目录（出 summary.txt/metrics.csv），
    # analyze_push.py 吃 run 目录（只出 push_summary.txt）；C 工况两者都要跑。
    jobs = [("analyze_walk.py", bag, "summary.txt")]
    if cond == "C":
        jobs.append(("analyze_push.py", run_dir, "push_summary.txt"))
    for script, target, marker in jobs:
        if os.path.exists(os.path.join(run_dir, "analysis", marker)) and not os.environ.get("FORCE"):
            continue
        print(f"[analyze] {name} ({script})")
        r = subprocess.run([sys.executable, os.path.join(RA9, "scripts", script), target],
                           check=False, capture_output=True, text=True)
        if r.returncode != 0:
            print(f"[analyze] WARN {name}/{script} 退出码 {r.returncode}: {r.stderr[-300:]}")


def load_metrics(run_dir):
    m = {}
    path = os.path.join(run_dir, "analysis", "metrics.csv")
    if os.path.exists(path):
        with open(path) as f:
            for row in csv.reader(f):
                if len(row) >= 3 and row[0] != "category":
                    m[f"{row[0]}.{row[1]}"] = row[2]
    summary = os.path.join(run_dir, "analysis", "summary.txt")
    txt = ""
    if os.path.exists(summary):
        txt = open(summary, encoding="utf-8").read()
    push = os.path.join(run_dir, "analysis", "push_summary.txt")
    ptxt = ""
    if os.path.exists(push):
        ptxt = open(push, encoding="utf-8").read()
    return m, txt, ptxt


def pick(m, txt, key, pattern, group=None):
    if key in m:
        return m[key]
    if pattern:
        g = re.search(pattern, txt)
        if g:
            return g.group(1)
    return "NA"


def fmt(v, nd=2):
    try:
        return f"{float(v):.{nd}f}"
    except (TypeError, ValueError):
        return str(v)


def main():
    if len(sys.argv) > 1:
        runs = [os.path.join(EXPERIMENTS, r.rstrip("/")) for r in sys.argv[1:]]
    else:
        runs = sorted(
            os.path.join(EXPERIMENTS, d) for d in os.listdir(EXPERIMENTS)
            if d.startswith("sim_freq_") and os.path.isdir(os.path.join(EXPERIMENTS, d))
        )
    rows = []
    for run_dir in runs:
        name = os.path.basename(run_dir)
        run_analysis(run_dir)
        m, txt, ptxt = load_metrics(run_dir)
        parts = name.split("_")
        cfg, cond, rep = (parts[2], parts[3], parts[4]) if len(parts) >= 5 else ("?", "?", "?")
        status = pick(m, txt, "status.status", r"STATUS:\s*(\w+)")
        row = {
            "run": name, "cfg": cfg, "cond": cond, "rep": rep, "status": status,
            "rtf": fmt(pick(m, txt, "recording.rtf", r"RTF:\s*([\d.]+)"), 3),
            "capture_pct": fmt(pick(m, txt, "recording.capture_pct",
                                    r"录包捕获率:\s*([\d.]+)"), 1),
            "vx_rmse": fmt(pick(m, txt, "base_tracking.vx_rmse",
                                r"RMSE ([\d.]+)\)")),
            "agree_pct": fmt(pick(m, txt, "contact.agree_pct",
                                  r"agree ([\d.]+)%")),
            "switch_err_ms": fmt(pick(m, txt, "contact.switch_err_ms",
                                      r"switch_err ([\d.]+) ms")),
            "torque_rms": fmt(pick(m, txt, "torque.rms_total_excl",
                                   r"torque tracking: rms ([\d.]+)")),
            "mpc_mean": fmt(pick(m, txt, "solve_time.mpc.mean",
                                 r"MPC: mean ([\d.]+)")),
            "mpc_p99": fmt(pick(m, txt, "solve_time.mpc.p99",
                                r"p99 ([\d.]+), max")),
            "mpc_max": fmt(pick(m, txt, "solve_time.mpc.max", r"max ([\d.]+) \| budget")),
            "mpc_over": fmt(pick(m, txt, "solve_time.mpc.over_budget_pct",
                                 r"MPC:.*over ([\d.]+)%")),
            "wbc_mean": fmt(pick(m, txt, "solve_time.wbc.mean",
                                 r"WBC: mean ([\d.]+)")),
            "wbc_p99": fmt(pick(m, txt, "solve_time.wbc.p99", r"WBC:.*p99 ([\d.]+), max")),
            "wbc_max": fmt(pick(m, txt, "solve_time.wbc.max",
                                r"WBC:.*max ([\d.]+) \| budget")),
            "wbc_over": fmt(pick(m, txt, "solve_time.wbc.over_budget_pct",
                                 r"WBC:.*over ([\d.]+)%")),
            "push_status": (re.search(r"STATUS:\s*([^\n(]+)", ptxt).group(1).strip()
                            if re.search(r"STATUS:", ptxt) else "NA"),
            "dphi_max": pick(m, ptxt, "recovery.dphi_max", r"dphi_max=([\d.]+)"),
            "dy_max": pick(m, ptxt, "recovery.dy_max", r"dy_max=([\d.]+)"),
            "t_rec": pick(m, ptxt, "recovery.t_rec", r"t_rec=([\d.]+|NA)"),
            "hiproll_peak": pick(m, ptxt, "recovery.hiproll_tau_peak",
                                 r"hiproll_tau_peak=([\d.]+)"),
        }
        rows.append(row)

    order = {c: i for i, c in enumerate(CFG_ORDER)}
    orderc = {c: i for i, c in enumerate(COND_ORDER)}
    rows.sort(key=lambda r: (order.get(r["cfg"], 99), orderc.get(r["cond"], 99), r["rep"]))

    os.makedirs(os.path.dirname(OUT_MD), exist_ok=True)
    cols = ["run", "cfg", "cond", "rep", "status", "rtf", "capture_pct", "vx_rmse",
            "agree_pct", "switch_err_ms", "torque_rms",
            "mpc_mean", "mpc_p99", "mpc_max", "mpc_over",
            "wbc_mean", "wbc_p99", "wbc_max", "wbc_over",
            "push_status", "dphi_max", "dy_max", "t_rec", "hiproll_peak"]
    with open(OUT_CSV, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=cols)
        w.writeheader()
        w.writerows(rows)

    header = ("| run | 配置 | 工况 | rep | STATUS | RTF | 捕获% | vx RMSE | agree% "
              "| switch_err | τ RMS | MPC mean/p99/max | MPC超 | WBC mean/p99/max | WBC超 "
              "| 恢复 | dphi_max | dy_max | t_rec | 髋滚转峰 |")
    sep = "|" + "---|" * 21
    lines = ["# 调频对照矩阵汇总", "",
             f"生成: {subprocess.run(['date', '-Iseconds'], capture_output=True, text=True).stdout.strip()}",
             "", header, sep]
    for r in rows:
        lines.append(
            f"| {r['run']} | {r['cfg']} | {r['cond']} | {r['rep']} | {r['status']} "
            f"| {r['rtf']} | {r['capture_pct']} | {r['vx_rmse']} | {r['agree_pct']} "
            f"| {r['switch_err_ms']} | {r['torque_rms']} "
            f"| {r['mpc_mean']}/{r['mpc_p99']}/{r['mpc_max']} | {r['mpc_over']} "
            f"| {r['wbc_mean']}/{r['wbc_p99']}/{r['wbc_max']} | {r['wbc_over']} "
            f"| {r['push_status']} | {r['dphi_max']} | {r['dy_max']} | {r['t_rec']} "
            f"| {r['hiproll_peak']} |")
    with open(OUT_MD, "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")
    print(f"[analyze] {len(rows)} run 汇总 -> {OUT_MD}")


if __name__ == "__main__":
    main()
