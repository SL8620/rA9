"""Generate thesis tables from the complete frequency matrix and step analysis."""
import csv
import math
from pathlib import Path
from statistics import mean

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "deliverables/C6/analysis"


def read(name):
    with (OUT / f"freq_matrix_{name}.csv").open() as stream:
        return {r["run"]: r for r in csv.DictReader(stream)}


def avg(rows, key):
    values = [float(r[key]) for r in rows]
    assert all(map(math.isfinite, values)), (key, rows)
    return mean(values)


def main():
    data, extra = read("summary"), read("extra")
    assert len(data) == 118 and len(extra) == 63
    for name, row in data.items():
        folder = ROOT / "experiments" / name
        params = dict(s.split("=", 1) for s in (folder / "params.txt").read_text().splitlines() if "=" in s)
        with (folder / "analysis/metrics.csv").open() as stream:
            metrics = {f"{k}.{i}": v for k, i, v in csv.reader(stream)}
        assert float(metrics["base_tracking.cmd_vx"]) == float(params["cmd_vx"])
        for loop in ("mpc","wbc"):
            assert float(row[loop+"_budget_ms"]) * float(params[loop+"_hz"]) == 1000
        row["duration"] = float(metrics["base_tracking.window_end_s"]) - float(metrics["base_tracking.window_start_s"])
        row["vx_mean"] = metrics["base_tracking.vx_mean"]
        if name in extra:
            row.update(extra[name])

    def group(cfg, cond, main_only=False):
        return [r for r in data.values() if r["cfg"] == cfg and r["cond"] == cond
                and (not main_only or int(r["rep"]) <= 3)]

    def good(rows):
        return [r for r in rows if r["status"] == "VALID" and
                (r["cond"] != "C" or r["t_rec_att"] != "NA")]

    lines = ["# 调频主矩阵复算结果", "",
             "只取各配置01至03号。运动和耗时按有效试次等权平均，最大值取所有有效试次的最大值。C按姿态判据计数。重复编号只作描述性配对。", ""]
    for loop, cfgs in [("mpc", ["M1","M2","B","M4"]), ("wbc", ["W1","W2","B","W4"])]:
        lines += [f"## {loop.upper()}", "",
                  "| Hz | 工况 | 完成 | 速度RMSE (m/s) | 双足一致率 (%) | 换相误差 (ms) | 均值 (ms) | P95 | P99 | 最大 | 均值占周期 (%) | 超周期 (%) |",
                  "|"+ "---|" * 12]
        for cfg in cfgs:
            for cond in "ABC":
                rows = good(group(cfg, cond, True))
                assert len(rows) == (2 if (cfg,cond)==("W2","C") else 3)
                hz = 1000/avg(rows,loop+"_budget_ms")
                keys = ["vx_rmse","agree_pct","switch_err_ms"]+[loop+"_"+k for k in ("mean","p95","p99","max","period_pct","over")]
                values = [max(float(r[key]) for r in rows) if key.endswith("_max") else avg(rows,key) for key in keys]
                lines.append(f"| {hz:.0f} | {cond} | {len(rows)}/3 | " + " | ".join(f"{v:.5f}" for v in values)+" |")
        lines += [""]
    lines += ["## 变速和扰动", "", "| 配置 | 提速/降速 (s) | 滚转峰值 (rad) | 姿态恢复 (s) |", "|---|---|---|---|"]
    for cfg in ["M1","M2","B","M4","W1","W2","W4"]:
        b, c = [good(group(cfg, cond, True)) for cond in "BC"]
        lines.append(f"| {cfg} | {avg(b,'step1_settle_s'):.3f}/{avg(b,'step2_settle_s'):.3f} | {avg(c,'dphi_max'):.5f} | {avg(c,'t_rec_att'):.5f} |")
    lines += ["", "求解耗时按设定周期归一，不含完整循环。切换和接触按左右足等权平均。姿态带为0.05 rad，保持1 s。B按实际指令阶跃对齐，速度以100 Hz插值后取0.5 s后向均值，进入±0.02 m/s并保持0.5 s。"]
    (OUT/"freq_matrix_results.md").write_text("\n".join(lines)+"\n")
    lines = ["# 附加仿真及基准重复复算结果", "", "基准含主矩阵的前三次，勿重复累计。C按姿态带判据统计，未完成起步的试次不解释为冲击后倒地。", "",
             "| 配置 | 条件 | A完成 | C完成 |", "|---|---|---|---|"]
    for cfg, desc in zip("B L1 L2 T1 T2 NS NB NC".split(), ["100/500 Hz","执行更新后等待2 ms（一个名义周期）","MPC求解后等待10 ms","两次规划调用间隔下限25 ms","WBC超过0.1 ms保持旧指令","摆动脚权重为零","基座姿态任务权重为零（baseAccel）","接触力权重为零"]):
        a,c = [group(cfg,k) for k in "AC"]
        lines.append(f"| {cfg} | {desc} | {len(good(a))}/{len(a)} | {len(good(c))}/{len(c)} |")
    lines += ["","## 长窗试验","","| 指令 (m/s) | 完成 | 窗长范围 (s) | 前向速度均值 (m/s) | RMSE (m/s) | 双足一致率 (%) |","|---|---|---|---|---|---|"]
    for cond, ref in [("E",0.1),("A",0.3)]:
        rows = good(group("LW",cond))
        t = [r["duration"] for r in rows]
        lines.append(f"| {ref} | {len(rows)}/3 | {min(t):.2f}–{max(t):.2f} | {avg(rows,'vx_mean'):.5f} | {avg(rows,'vx_rmse'):.5f} | {avg(rows,'agree_pct'):.3f} |")
    lines += ["", "L1_A_01使用重录包。B_A_07未注入延迟，归入基准。基准追加批与首批代码版本不同，失败原因未单独识别。附加组不进入主矩阵配对。"]
    (OUT/"freq_matrix_addon_ablation.md").write_text("\n".join(lines)+"\n")


if __name__ == "__main__":
    main()
