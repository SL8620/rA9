#!/usr/bin/env python3
"""check_worstcase_peaks.py — 逐 run /targetTorque 全程逐关节峰值与截尾标注（R2-M3 踝轴最坏值口径）。

口径：全录制段 |targetTorque| 逐关节最大值（不截稳态窗，保守上界）。
截尾判定：|peak| 与运行界 LIM 差 < 1e-3 记 CENSORED（仿真 MuJoCo 钳制 / 实机界值生效均可能）。
覆盖：sim_data/*_2x（45 run）+ real/*_0x（42 run），base+push 全量。
输出：deliverables/C6/analysis/worstcase_peaks.csv + worstcase_peaks_summary.txt
用法：source /opt/ros/jazzy/setup.bash && python3 scripts/check_worstcase_peaks.py [--only-base]
"""
import csv
import glob
import os
import sys
from concurrent.futures import ProcessPoolExecutor

import numpy as np

try:
    from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions
except ModuleNotFoundError:
    for p in glob.glob("/opt/ros/*/lib/python3*/site-packages"):
        sys.path.insert(0, p)
    from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
# 逐关节运行界（task_.info torqueLimitsTask，每侧 [髋滚转,髋偏航,髋俯仰,膝,踝俯仰,踝滚转]）
LIM = [200, 200, 320, 320, 200, 200] * 2
AXES = {
    "hip_roll": [0, 6], "hip_yaw": [1, 7], "hip_pitch": [2, 8],
    "knee": [3, 9], "ankle_pitch": [4, 10], "ankle_roll": [5, 11],
}
TOPIC = "/targetTorque"


def find_bag(run_dir):
    for cand in (os.path.join(run_dir, "bag"), run_dir):
        if glob.glob(os.path.join(cand, "*.mcap")):
            return cand
    return None


def read_topic(bag_dir):
    reader = SequentialReader()
    reader.open(StorageOptions(uri=bag_dir, storage_id="mcap"),
                ConverterOptions(input_serialization_format="cdr",
                                 output_serialization_format="cdr"))
    types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()}
    if TOPIC not in types:
        return None
    out = []
    while reader.has_next():
        topic, data, ts = reader.read_next()
        if topic == TOPIC:
            msg = deserialize_message(data, types[TOPIC])
            raw = getattr(msg, "value", getattr(msg, "data", msg))
            v = np.asarray(raw, dtype=float).ravel()
            out.append(v)
    reader.close()
    return np.vstack(out) if out else None


def process(run):
    side, name = run
    run_dir = os.path.join(ROOT, "sim_data" if side == "sim" else "real", name)
    bag = find_bag(run_dir)
    if bag is None:
        return {"run": name, "side": side, "status": "NO_BAG"}
    try:
        v = read_topic(bag)
    except Exception as e:  # 读包失败如实记录
        return {"run": name, "side": side, "status": f"ERR:{e}"}
    if v is None or v.shape[1] < 12:
        return {"run": name, "side": side, "status": "NO_DATA"}
    v = v[:, :12]
    peaks = np.abs(v).max(axis=0)
    row = {"run": name, "side": side,
           "set": "push" if "_push_" in name else "base",
           "status": "OK", "n_samples": len(v)}
    for i, p in enumerate(peaks):
        row[f"j{i}"] = round(float(p), 1)
        row[f"j{i}_cen"] = "Y" if abs(p - LIM[i]) < 1e-3 else "N"
    return row


def main():
    only_base = "--only-base" in sys.argv
    runs = []
    for d in sorted(glob.glob(os.path.join(ROOT, "sim_data", "*"))):
        n = os.path.basename(d)
        if os.path.isdir(d) and (not only_base or "_base_" in n):
            runs.append(("sim", n))
    for d in sorted(glob.glob(os.path.join(ROOT, "real", "*"))):
        n = os.path.basename(d)
        if os.path.isdir(d) and (not only_base or "_base_" in n):
            runs.append(("real", n))
    print(f"runs={len(runs)}")
    with ProcessPoolExecutor(max_workers=8) as ex:
        rows = list(ex.map(process, runs))
    outdir = os.path.join(ROOT, "deliverables", "C6", "analysis")
    os.makedirs(outdir, exist_ok=True)
    cols = ["run", "side", "set", "status", "n_samples"]
    for i in range(12):
        cols += [f"j{i}", f"j{i}_cen"]
    with open(os.path.join(outdir, "worstcase_peaks.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=cols, extrasaction="ignore")
        w.writeheader()
        for r in rows:
            w.writerow(r)
    # 汇总：分侧/分集/分轴，max-of-max、均值±std（逐 run 峰值）、截尾计数
    lines = ["# 逐 run /targetTorque 全程峰值与最坏值口径汇总（R2-M3）", ""]
    ok = [r for r in rows if r.get("status") == "OK"]
    lines.append(f"OK runs: {len(ok)} / {len(runs)}（其余为 NO_BAG/NO_DATA/ERR，见 CSV）")
    for side in ("sim", "real"):
        for sset in ("base", "push", "all"):
            sel = [r for r in ok if r["side"] == side and (sset == "all" or r["set"] == sset)]
            if not sel:
                continue
            lines.append(f"\n## {side} / {sset}（n={len(sel)}）")
            for ax, idx in AXES.items():
                vals = np.array([[r[f"j{i}"] for i in idx] for r in sel], dtype=float)
                cen = np.array([[r[f"j{i}_cen"] == "Y" for i in idx] for r in sel])
                mom = vals.mean(axis=0)
                lines.append(
                    f"{ax}: max-of-max={vals.max():.1f}  mean±std(L/R)="
                    f"{mom[0]:.1f}±{vals[:,0].std():.1f}/{mom[1]:.1f}±{vals[:,1].std():.1f}"
                    f"  per-side max(L/R)={vals[:,0].max():.1f}/{vals[:,1].max():.1f}"
                    f"  CENSORED={int(cen.sum())}格（界值{[LIM[i] for i in idx]}）")
    txt = "\n".join(lines) + "\n"
    with open(os.path.join(outdir, "worstcase_peaks_summary.txt"), "w") as f:
        f.write(txt)
    print(txt)


if __name__ == "__main__":
    main()
