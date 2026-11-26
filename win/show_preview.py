"""编排预览：不接硬件，按 arm_test.py show 的同样规则（到时间且该关节空闲才开始、平滑加减速）
算出各关节的参考轨迹，打印时间表、画图（每个关节一栏 + 速度），用来写/改编排。

    python show_preview.py ../shows/wave.json
    python show_preview.py ../shows/wave.json --show      # 画完直接打开图
    python show_preview.py ../shows/arm2_wave.json --arm 2   # 第二只手臂（关节表 config/arm2，2026-10-29 换零位后）
    python show_preview.py ../shows/arm3_random_1.json --arm 3   # 第三只手臂（关节表 config/arm3，2026-10-29 换零位后）
    python show_preview.py ../shows/dual_random_3_1.json --arm 23   # 两只手臂一起（关节名 a2_… / a3_…）
"""
from __future__ import annotations

import argparse
import os
import sys
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import arm_protocol as proto  # noqa: E402
import arm_test as at  # noqa: E402

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei"]
plt.rcParams["axes.unicode_minus"] = False


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("script")
    ap.add_argument("--show", action="store_true")
    ap.add_argument("--arm", choices=["1", "2", "3", "4", "23", "24"], default="1")
    a = ap.parse_args()
    if a.arm in at.DUAL_ARMS:
        joints = proto.load_arms({x: HERE.parent / "config" / f"arm{x}" / "joints.csv" for x in at.DUAL_ARMS[a.arm]})
    elif a.arm != "1":
        joints = proto.load_joints(HERE.parent / "config" / f"arm{a.arm}" / "joints.csv")
    else:
        joints = proto.load_joints()
    title, steps = at.load_show(a.script, joints, 400.0)
    used = [j for j in joints if any(s.joint.name == j.name for s in steps)]
    home = {j.name: at.home_deg(j) for j in used}
    plan = at.plan_show(steps, home)
    print(f"编排「{title}」：{len(steps)} 步，约 {max(t1 for _, t1, _, _ in plan):.1f} s")
    for st, (t0, t1, p0, vp) in zip(steps, plan):
        warn = ""
        if abs(st.to - p0) > 3 and vp < at.SHOW_SLOW_WARN.get(st.joint.base_name, 0):
            warn = f"  ← 峰速低于 {at.SHOW_SLOW_WARN[st.joint.base_name]:g}，可能卡顿"
        j = st.joint
        if j.min_deg is not None and j.max_deg is not None and not (j.min_deg + at.LIMIT_MARGIN_DEG <= st.to <= j.max_deg - at.LIMIT_MARGIN_DEG):
            warn += f"  ← 超出允许范围 {j.min_deg + at.LIMIT_MARGIN_DEG:+g}..{j.max_deg - at.LIMIT_MARGIN_DEG:+g}°"
        late = f"（晚 {t0 - st.at:.2f}s）" if t0 > st.at + 1e-6 else ""
        print(f"  {t0:6.2f}～{t1:6.2f}s  {j.label:4s} {p0:+6.1f} → {st.to:+6.1f}°  峰速 {vp:5.1f}°/s{late}"
              + (f"  {st.note}" if st.note else "") + warn)

    for a0, b0, k in (at.show_risks(steps, home) if a.arm == "1" else []):     # 这些姿态规则是第一只手臂的（同 arm_test.py）
        print(f"  注意：{a0:.2f}～{b0:.2f}s {k}")

    # 用和实机一样的 Timeline 采样轨迹
    tl = at.Timeline(steps, title)
    refs = {j.reply_id: home[j.name] for j in used}
    dt, t, T = 0.005, 0.0, max(t1 for _, t1, _, _ in plan) + 0.5
    tl.start(0.0, refs)
    ts, ps, vs = [], {j.reply_id: [] for j in used}, {j.reply_id: [] for j in used}
    while t <= T:
        out, _ = tl.sample(t, refs)
        for j in used:
            p, v = out.get(j.reply_id, (refs[j.reply_id], 0.0))
            ps[j.reply_id].append(p); vs[j.reply_id].append(v)
        ts.append(t)
        t += dt
    fig, ax = plt.subplots(len(used) + 1, 1, figsize=(14, 2.2 * (len(used) + 1)), sharex=True)
    for a_, j in zip(ax, used):
        a_.plot(ts, ps[j.reply_id], lw=1.2)
        a_.set_ylabel(f"{j.label} °")
        a_.grid(alpha=0.3)
        for st, (t0, t1, _, _) in zip(steps, plan):
            if st.joint.name == j.name and st.note:
                a_.annotate(st.note, (t0, st.to), fontsize=8, color="gray")
    for j in used:
        ax[-1].plot(ts, vs[j.reply_id], lw=0.9, label=j.label)
    ax[-1].set_ylabel("°/s"); ax[-1].legend(fontsize=8, ncol=5); ax[-1].grid(alpha=0.3); ax[-1].set_xlabel("s（编排开始后）")
    fig.suptitle(f"编排预览「{title}」", fontsize=10)
    plt.tight_layout()
    out = Path(a.script).with_suffix(".png")
    plt.savefig(out, dpi=75)
    print(f"图：{out}")
    if a.show:
        os.startfile(out)


if __name__ == "__main__":
    main()
