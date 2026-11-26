"""换零件前后对比：同一条 sweep 命令跑两次（换前、换后），按角度箱、按方向比较匀速段的平均 PWM。

往正、往负匀速经过同一角度时（已扣掉记录里的速度项）：
  中值 (PWM_正 + PWM_负)/2 = 重力 + 常数        半差 (PWM_正 − PWM_负)/2 = 平均摩擦
换零件（齿轮）后重力不变，所以“半差”的变化就是摩擦的变化，“中值”的变化是两个方向摩擦不对称的变化（或重力/零点变了）。
另外按速度档列出跟踪误差、卡住比例，看现在的补偿是推多了（超前）还是推少了（落后）。

    python compare_ff.py ..\\logs\\arm2\\run_upper_arm_sweep_旧.csv ..\\logs\\arm2\\run_upper_arm_sweep_新.csv
    python compare_ff.py 旧.csv 新.csv --bin 15 --min-speed 60
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import arm_protocol as proto  # noqa: E402
from analyze_run import hw_time, load  # noqa: E402


def profile(csv_path, bin_deg, min_speed):
    meta, data = load(Path(csv_path))
    joints = {j.name: j for j in proto.joints_for(meta)}
    j = joints[meta["joint"]]
    d = data[j.reply_id]
    base = (meta["joints"].get(j.name) or {}).get("base_deg") or 0.0
    ang = d["pos"] * j.deg_per_count + base
    ref = d["p_ref"] * j.deg_per_count + base
    v = d["v_ff"] * 64 * j.deg_per_count                     # 参考速度 °/s
    th = hw_time(d, d["t"])
    vw = (np.interp(th + 0.03, th, ang) - np.interp(th - 0.03, th, ang)) / 0.06
    visc = meta.get("ff", {}).get(j.name, {}).get("visc", [0.0, 0.0])
    pwm = d["pwm_est"] - np.where(v > 0, visc[0], visc[1]) * v
    cru = np.zeros(len(v), bool)
    mv = np.where(np.abs(v) > 0.5)[0]
    for sg in np.split(mv, np.where(np.diff(mv) > 1)[0] + 1) if len(mv) else []:
        pk = np.abs(v[sg]).max()
        if pk >= min_speed:
            cru[sg[np.abs(np.abs(v[sg]) - pk) < 0.5]] = True
    ok = cru & (np.sign(vw) == np.sign(v)) & (np.abs(vw) > 0.3 * np.abs(v))
    lo = np.floor(ang[ok].min() / bin_deg) * bin_deg if ok.any() else 0
    hi = np.ceil(ang[ok].max() / bin_deg) * bin_deg if ok.any() else 0
    rows = {}
    for b in np.arange(lo, hi, bin_deg):
        kp = ok & (v > 0) & (ang >= b) & (ang < b + bin_deg)
        kn = ok & (v < 0) & (ang >= b) & (ang < b + bin_deg)
        up = pwm[kp].mean() if kp.sum() > 10 else np.nan
        dn = pwm[kn].mean() if kn.sum() > 10 else np.nan
        rows[round(b + bin_deg / 2, 1)] = (up, dn)
    # 每个速度档、每个方向：平均误差（实际 − 参考，往正时负 = 落后）、卡住比例
    speeds = {}
    for sg in np.split(mv, np.where(np.diff(mv) > 1)[0] + 1) if len(mv) else []:
        pk = int(5 * round(float(np.abs(v[sg]).max()) / 5))
        if pk < min_speed:                                   # 回零、回上电位置的慢段不算
            continue
        sgn = 1 if v[sg].mean() > 0 else -1
        m = sg[np.abs(v[sg]) > 0.3 * pk]
        e = (ang[m] - ref[m]) * sgn                          # + = 超前、− = 落后（按运动方向）
        stuck = float(np.mean(np.abs(vw[m]) < 0.15 * pk)) if len(m) else 0.0
        s = speeds.setdefault((pk, sgn), [[], [], []])
        s[0].append(float(np.mean(e)) if len(e) else 0.0)
        s[1].append(float(np.max(np.abs(e))) if len(e) else 0.0)
        s[2].append(stuck)
    return meta, j, rows, speeds


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("before")
    ap.add_argument("after")
    ap.add_argument("--bin", type=float, default=15.0)
    ap.add_argument("--min-speed", type=float, default=60.0, help="只用参考峰速 ≥ 它的匀速段 °/s")
    a = ap.parse_args()
    out = []
    for p in (a.before, a.after):
        out.append(profile(p, a.bin, a.min_speed))
    (m0, j, r0, s0), (m1, _, r1, s1) = out
    print(f"{j.label}：换前 {Path(a.before).name} → 换后 {Path(a.after).name}（匀速段 ≥{a.min_speed:g}°/s，已扣速度项）")
    print("   角度    换前 正/负 PWM       换后 正/负 PWM       半差(摩擦) 前→后      中值 前→后")
    dh, dm = [], []
    for c in sorted(set(r0) | set(r1)):
        u0, n0 = r0.get(c, (np.nan, np.nan))
        u1, n1 = r1.get(c, (np.nan, np.nan))
        h0, h1 = (u0 - n0) / 2, (u1 - n1) / 2
        md0, md1 = (u0 + n0) / 2, (u1 + n1) / 2
        if not np.isnan(h0 - h1):
            dh.append(h1 - h0)
            dm.append(md1 - md0)
        print(f"  {c:+6.1f}°  {u0:+6.0f} / {n0:+6.0f}    {u1:+6.0f} / {n1:+6.0f}    {h0:5.0f} → {h1:5.0f}    {md0:+6.0f} → {md1:+6.0f}")
    if dh:
        print(f"  平均：摩擦（半差）变化 {np.mean(dh):+.0f}，中值变化 {np.mean(dm):+.0f}"
              f" → 往正需要的推力约变 {np.mean(dh) + np.mean(dm):+.0f}，往负约变 {-(np.mean(dm) - np.mean(dh)):+.0f}（取绝对值，正 = 要更多）")
    print("   速度档  方向   平均误差 前→后（+超前 −落后）   最大误差 前→后    卡住 前→后")
    for key in sorted(set(s0) | set(s1)):
        pk, sgn = key
        a0, a1 = s0.get(key), s1.get(key)
        f = lambda s, i, fn: fn(s[i]) if s else float("nan")  # noqa: E731
        print(f"  {pk:5d}°/s  {'往正' if sgn > 0 else '往负'}   {f(a0, 0, np.mean):+5.1f}° → {f(a1, 0, np.mean):+5.1f}°"
              f"          {f(a0, 1, max):4.1f}° → {f(a1, 1, max):4.1f}°     {f(a0, 2, max) * 100:4.0f}% → {f(a1, 2, max) * 100:4.0f}%")


if __name__ == "__main__":
    main()
