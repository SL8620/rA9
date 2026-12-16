#!/usr/bin/env python3
"""P06/P07 连续帧图：从录包重放 MuJoCo 离屏渲染，拼带注记帧条。

P06 平地行走连续帧：稳态窗内一个完整 trot 周期（0.9 s）等距 7 帧，
   固定机位与尺度，逐帧标 t 与支撑侧（按 /simContactFlag 实测接触）。
P07 扰动恢复连续帧：以 /sim_push_fired 为 t=0 的 6 帧
   （施力前/施力/最大偏离/恢复中/恢复判据/稳定），标力方向、冲量、
   相对时刻与恢复判据。

图件约定：无软件 UI、中文横排、标注白底、固定相机尺度、PNG 300 dpi。
用法: python3 scripts/make_frame_strips.py [p06|p07|all]
"""
import math
import os
import re
import sys

if "AMENT_PREFIX_PATH" not in os.environ:
    _cmd = 'source /opt/ros/jazzy/setup.bash 2>/dev/null; exec python3 "$0" "$@"'
    os.execvp("bash", ["bash", "-c", _cmd, os.path.abspath(__file__)] + sys.argv[1:])

os.environ.setdefault("MUJOCO_GL", "glfw")
import numpy as np                      # noqa: E402
import mujoco                           # noqa: E402
import matplotlib                       # noqa: E402
matplotlib.use("Agg")
import matplotlib.pyplot as plt         # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from analyze_walk import read_bag       # noqa: E402

RA9 = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
EXPERIMENTS = os.path.join(RA9, "experiments")
OUT_DIR = os.path.join(RA9, "deliverables/C6/figures")
MJCF = os.path.join(RA9, "install/humanoid_legged_description/share/"
                         "humanoid_legged_description/mjcf/humanoid_legged_control_.xml")

def _ensure_sc_font():
    """matplotlib 认不到 ttc 集合里的 SC 面（addfont 只注册首面 JP）：
    用 fonttools 抽出 SC 面缓存后注册，保证简体字形规范。"""
    from matplotlib import font_manager
    try:
        font_manager.findfont(
            font_manager.FontProperties(family="Noto Sans CJK SC"),
            fallback_to_default=False)
        return
    except ValueError:
        pass
    cache = "/tmp/NotoSansCJKsc-Regular.ttf"
    if not os.path.exists(cache):
        from fontTools.ttLib import TTCollection
        tc = TTCollection("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc")
        for f in tc.fonts:
            if f["name"].getDebugName(1) == "Noto Sans CJK SC":
                f.save(cache)
                break
    font_manager.fontManager.addfont(cache)


_ensure_sc_font()
plt.rcParams["font.sans-serif"] = ["Noto Sans CJK SC", "DejaVu Sans", "Droid Sans Fallback"]
plt.rcParams["axes.unicode_minus"] = False

IMU_OFFSET = np.array([-0.3605, 0.0, -0.133])   # MJCF <body name="site" pos=...>

_model = mujoco.MjModel.from_xml_path(MJCF)
_model.vis.global_.offwidth = 1600      # 离屏缓冲默认 640x480 不够 300dpi 帧
_model.vis.global_.offheight = 1200
# 图件清洁化：地板去网格贴图（纯浅灰）、隐藏 site 标记点（红黑点噪音）
for _g in range(_model.ngeom):
    if _model.geom_type[_g] == mujoco.mjtGeom.mjGEOM_PLANE:
        _model.geom_matid[_g] = -1
        _model.geom_rgba[_g] = [0.93, 0.93, 0.93, 1.0]
_data = mujoco.MjData(_model)
renderer = mujoco.Renderer(_model, height=640, width=800)
_opt = mujoco.MjvOption()
_opt.sitegroup[:] = 0          # 隐藏 site 标记（红黑点噪音）
_opt.flags[mujoco.mjtVisFlag.mjVIS_TRANSPARENT] = False


def quat_to_rot(qx, qy, qz, qw):
    return np.array([
        [1 - 2*(qy*qy + qz*qz), 2*(qx*qy - qz*qw), 2*(qx*qz + qy*qw)],
        [2*(qx*qy + qz*qw), 1 - 2*(qx*qx + qz*qz), 2*(qy*qz - qx*qw)],
        [2*(qx*qz - qy*qw), 2*(qy*qz + qx*qw), 1 - 2*(qx*qx + qy*qy)]])


def load_run(run_dir):
    """相对时间轴（t − 首个 ground_truth 时间戳）的各话题数组。"""
    topics = ["/ground_truth/state", "/jointsPosVel", "/simContactFlag",
              "/sim_push_fired", "/cmd_vel"]
    out = {t: [] for t in topics}
    for topic, ts, msg in read_bag(os.path.join(run_dir, "bag"), topics):
        if topic == "/ground_truth/state":
            p, q, v = msg.pose.pose.position, msg.pose.pose.orientation, msg.twist.twist.linear
            out[topic].append((ts, p.x, p.y, p.z, q.x, q.y, q.z, q.w, v.x))
        elif topic == "/jointsPosVel":
            out[topic].append((ts, list(msg.data)))
        elif topic == "/simContactFlag":
            out[topic].append((ts, list(msg.data)))
        elif topic == "/sim_push_fired":
            d = msg.data
            out[topic].append((ts, float(d[0]) if hasattr(d, "__len__") else float(d)))
        else:
            out[topic].append((ts, msg.linear.x))
    t0 = out["/ground_truth/state"][0][0]
    return {k: [(r[0] - t0,) + tuple(r[1:]) for r in v] for k, v in out.items()}


def set_qpos(gt_row, joints_row):
    _data.qpos[0:3] = gt_row[1:4] - quat_to_rot(*gt_row[4:8]) @ IMU_OFFSET
    _data.qpos[3:7] = [gt_row[7], gt_row[4], gt_row[5], gt_row[6]]   # → (w,x,y,z)
    _data.qpos[7:19] = joints_row[1][0:12]
    mujoco.mj_forward(_model, _data)


def nearest(rows, t, key=0):
    ts = np.array([r[key] for r in rows])
    i = int(np.clip(np.searchsorted(ts, t), 1, len(ts) - 1))
    return rows[i] if abs(ts[i] - t) < abs(ts[i - 1] - t) else rows[i - 1]


def render_frame(raw, t, cam):
    g = nearest(raw["/ground_truth/state"], t)
    j = nearest(raw["/jointsPosVel"], t)
    set_qpos(g, j)
    renderer.update_scene(_data, camera=cam, scene_option=_opt)
    return renderer.render()


def support_label(raw, t, win=0.04):
    """支撑侧按 ±win 窗口内多数表决去抖（/simContactFlag 有接触抖动，
    直接取最近单点会把支撑期标成腾空/跳变）。"""
    rows = [r for r in raw["/simContactFlag"] if abs(r[0] - t) <= win]
    if not rows:
        rows = [nearest(raw["/simContactFlag"], t)]
    votes = {"左支撑": 0, "右支撑": 0, "双支撑": 0, "腾空": 0}
    for r in rows:
        fl = r[1]
        if len(fl) < 4:
            continue
        left = bool(fl[0] or fl[2])
        right = bool(fl[1] or fl[3])
        key = ("双支撑" if left and right else "左支撑" if left
               else "右支撑" if right else "腾空")
        votes[key] += 1
    return max(votes, key=votes.get) if sum(votes.values()) else ""


def attitude_series(raw):
    gt = raw["/ground_truth/state"]
    t = np.array([r[0] for r in gt])
    roll, pitch = [], []
    for r in gt:
        qx, qy, qz, qw = r[4:8]
        roll.append(math.atan2(2*(qw*qx + qy*qz), 1 - 2*(qx*qx + qy*qy)))
        sp = max(-1.0, min(1.0, 2*(qw*qy - qz*qx)))
        pitch.append(math.asin(sp))
    return t, np.array(roll), np.array(pitch)


def steady_window(run_dir):
    p = os.path.join(run_dir, "analysis", "summary.txt")
    if os.path.exists(p):
        g = re.search(r"steady window: \[([\d.]+), ([\d.]+)\]", open(p, encoding="utf-8").read())
        if g:
            return float(g.group(1)), float(g.group(2))
    return None


def strip(frames, titles, header, footer, out_path, arrow=None):
    """帧条拼图：frames=图片列表, titles=逐帧小标, header/footer=条头/条脚注记。
    arrow=(帧序号, 起点xy∈[0,1], 终点xy∈[0,1], 文字) 画力方向箭头。"""
    n = len(frames)
    fig_w = 3.0 * n
    fig, axes = plt.subplots(1, n, figsize=(fig_w, 3.05), dpi=300)
    axes = np.atleast_1d(axes)
    for ax, img, title in zip(axes, frames, titles):
        ax.imshow(img)
        ax.set_title(title, fontsize=11, pad=6)
        ax.set_xticks([])
        ax.set_yticks([])
        for s in ax.spines.values():
            s.set_edgecolor("#888888")
    if arrow is not None:
        k, (x0, y0), (x1, y1), txt = arrow
        axk = axes[k]
        axk.annotate("", xy=(x1, y1), xytext=(x0, y0),
                     arrowprops=dict(arrowstyle="-|>", lw=2.2, color="#cc0000"),
                     xycoords="axes fraction")
        axk.text((x0 + x1) / 2, (y0 + y1) / 2 + 0.06, txt, fontsize=10.5,
                 color="#cc0000", ha="center", va="bottom",
                 bbox=dict(boxstyle="round,pad=0.22", fc="white", ec="#cc0000", lw=0.8))
    fig.suptitle(header, fontsize=12.5, y=0.99)
    fig.text(0.5, 0.015, footer, fontsize=10.5, ha="center",
             bbox=dict(boxstyle="round,pad=0.3", fc="white", ec="#999999", lw=0.6))
    fig.tight_layout(rect=(0, 0.055, 1, 0.955))
    fig.savefig(out_path, facecolor="white")
    plt.close(fig)
    print(f"[frames] -> {out_path}")


def make_p06(run_name="sim_freq_B_A_01"):
    run_dir = os.path.join(EXPERIMENTS, run_name)
    raw = load_run(run_dir)
    win = steady_window(run_dir)
    if not win:
        raise RuntimeError(f"{run_name} 无稳态窗")
    t_start = win[0] + 0.3 * (win[1] - win[0])
    times = list(np.arange(t_start, t_start + 0.9 + 1e-9, 0.15))[:7]   # 一个 trot 周期

    # 固定机位：侧视（azimuth 90），跟随窗口中点的 x，全帧同一参数
    gt = raw["/ground_truth/state"]
    x_mid = float(np.mean([r[1] for r in gt if win[0] <= r[0] <= win[1]]))
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.lookat = [x_mid, 0.0, 0.55]
    cam.distance = 2.4
    cam.azimuth = 270          # 机器人朝 +x，270° 下行走方向=画面从左到右
    cam.elevation = -8

    frames, titles = [], []
    for t in times:
        frames.append(render_frame(raw, t, cam))
        rel = t - t_start
        rel = 0.0 if abs(rel) < 0.005 else rel
        titles.append(f"t = {rel:+.2f} s\n{support_label(raw, t)}")
    header = (f"平地行走连续帧（0.3 m/s，{run_name}，trot 周期 0.9 s）")
    footer = "机位与尺度固定；支撑侧按实测接触标志标注（左/右/双支撑）"
    strip(frames, titles, header, footer,
          os.path.join(OUT_DIR, "fig_P06_walk_frames.png"))


def make_p07(run_name="sim_freq_W1_C_01"):
    """试次选择（2026-12-16）：基线 B_C 各试次 dphi≈0.032 rad 未越恢复判据阈值
    （t_rec=0，无明确越阈过程）；W1_C_01 dphi 0.0547 rad 越阈且 t_rec=0.17 s
    完整恢复——符合计划书"选确实出现姿态偏离并恢复的试次"。"""
    run_dir = os.path.join(EXPERIMENTS, run_name)
    raw = load_run(run_dir)
    push = raw["/sim_push_fired"]
    if not push:
        raise RuntimeError(f"{run_name} 无 /sim_push_fired 回执")
    t_push = push[0][0]
    t_roll, roll, pitch = attitude_series(raw)
    # 姿态偏离 = 相对推力前基线的偏差（行走本身有 ±0.03 rad 步态摆动，
    # 绝对 roll 峰值会落在摆动相——2026-12-16 教训）
    base = (t_roll >= t_push - 1.0) & (t_roll <= t_push - 0.5)
    roll0, pitch0 = float(np.mean(roll[base])), float(np.mean(pitch[base]))
    dev = np.maximum(np.abs(roll - roll0), np.abs(pitch - pitch0))
    sel = (t_roll >= t_push) & (t_roll < t_push + 3.0)
    t_maxdev = float(t_roll[sel][np.argmax(dev[sel])])

    # 恢复判据时刻：取 push_summary 的 t_rec（相对施力），无越阈则退 1.5 s
    t_rec_rel = 1.5
    psum = os.path.join(run_dir, "analysis", "push_summary.txt")
    if os.path.exists(psum):
        g = re.search(r"t_rec=([\d.]+) s", open(psum, encoding="utf-8").read())
        if g and float(g.group(1)) > 0:
            t_rec_rel = float(g.group(1))
    t_rec_abs = t_push + t_rec_rel

    # 帧序列（严格时序，间隔 <0.08 s 去重）：施力前/施力/最大偏离/[恢复中]/恢复判据/稳定
    keys = [(t_push - 0.4, "施力前"), (t_push, "施力瞬间"),
            (t_maxdev, "最大姿态偏离")]
    if t_rec_abs - t_maxdev > 0.25:
        keys.append((t_maxdev + 0.5 * (t_rec_abs - t_maxdev), "恢复中"))
    keys += [(t_rec_abs, "恢复判据满足"), (t_push + 2.5, "稳定")]
    keys.sort()
    pruned = []
    for tt, tag in keys:
        if pruned and tt - pruned[-1][0] < 0.03:      # 仅去真重复，接近的帧保留
            continue
        pruned.append((tt, tag))
    times = [k[0] for k in pruned]
    label_of = dict(pruned)

    gt = raw["/ground_truth/state"]
    x_mid = float(np.mean([r[1] for r in gt if t_push - 1 <= r[0] <= t_push + 3]))
    y_mid = float(np.mean([r[2] for r in gt if t_push - 1 <= r[0] <= t_push + 3]))
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.lookat = [x_mid, y_mid, 0.55]
    cam.distance = 2.7
    cam.azimuth = 235          # 3/4 视角：侧向偏离（+y）在此视角才可见；纯侧视 +y 是景深方向
    cam.elevation = -10

    frames, titles = [], []
    for t in times:
        frames.append(render_frame(raw, t, cam))
        tag = label_of[t]
        rel = t - t_push
        rel = 0.0 if abs(rel) < 0.005 else rel
        titles.append(f"t = {rel:+.2f} s（{tag}）")
    header = (f"侧向冲击恢复连续帧（0.1 m/s 行走，{run_name}，W1 组 100/100 Hz，"
              f"冲量 6.2 N·s / 80 ms）")
    footer = ("恢复判据：姿态角进入 ε 带且基座平滑位移速率 < 0.02 m/s（1.5 s 平滑窗）；"
              "施力时刻以推力回执为 t = 0")
    strip(frames, titles, header, footer,
          os.path.join(OUT_DIR, "fig_P07_recovery_frames.png"),
          arrow=(1, (0.16, 0.80), (0.38, 0.62),
                 "侧向冲击 6.2 N·s（+y，垂直行进方向）"))


if __name__ == "__main__":
    what = sys.argv[1] if len(sys.argv) > 1 else "all"
    os.makedirs(OUT_DIR, exist_ok=True)
    if what in ("p06", "all"):
        make_p06()
    if what in ("p07", "all"):
        make_p07()
