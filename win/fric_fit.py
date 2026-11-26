r"""从一次 sweep 记录重新辨识一个关节的前馈：回中系数（spring）、两个方向的基准摩擦、按角度的摩擦表。

做法：只用匀速段（参考速度达到该段峰值、实际在动），先扣掉记录里用的速度项和重力项，
  中值 = (往正 PWM + 往负 PWM)/2 → 拟合 回中×角度 + 常数（--fit-spring 时）
  每个方向：需要的摩擦 = 方向 ×(PWM − 回中×角度 − 重力) − 速度项；基准取各角度箱的中位数，表 = 各箱 − 基准（>150 的部分按 80%）

    python fric_fit.py ..\logs\run_shoulder_roll_sweep_xxx.csv --fit-spring --bin 10 --min-speed 80
输出可以直接用作 --spring-ff / --fric-ff / --fric-map="..." 试跑。
"""
from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import arm_protocol as proto  # noqa: E402
from analyze_run import hw_time, load  # noqa: E402


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("csv")
    ap.add_argument("--bin", type=float, default=10.0, help="摩擦表箱宽 °")
    ap.add_argument("--min-speed", type=float, default=60.0, help="只用参考速度 ≥ 它的匀速段 °/s（低速卡顿多）")
    ap.add_argument("--fit-spring", action="store_true", help="重新拟合回中系数（不给就用记录里的）")
    a = ap.parse_args()
    meta, data = load(Path(a.csv))
    joints = {j.name: j for j in proto.joints_for(meta)}
    j = joints[meta["joint"]]
    cpd = 1.0 / j.deg_per_count
    d = data[j.reply_id]
    base = (meta["joints"].get(j.name) or {}).get("base_deg") or 0.0
    ang = d["pos"] / cpd + base
    v = d["v_ff"] * 64 / cpd
    pwm = d["pwm_est"]
    th = hw_time(d, d["t"])
    vw = (np.interp(th + 0.03, th, ang) - np.interp(th - 0.03, th, ang)) / 0.06
    ff = meta.get("ff", {}).get(j.name, {})
    visc = ff.get("visc", [0.0, 0.0])
    grav = ff.get("grav", 0.0) * np.sin(np.radians(ang - ff.get("grav_zero", 0.0))) if ff.get("grav") else 0.0 * ang
    cru = np.zeros(len(v), bool)
    mv = np.where(np.abs(v) > 0.5)[0]
    for sg in np.split(mv, np.where(np.diff(mv) > 1)[0] + 1) if len(mv) else []:
        pk = np.abs(v[sg]).max()
        if pk >= a.min_speed:
            cru[sg[np.abs(np.abs(v[sg]) - pk) < 0.5]] = True
    ok = cru & (np.sign(vw) == np.sign(v)) & (np.abs(vw) > 0.3 * np.abs(v))
    p0 = pwm - np.where(v > 0, visc[0], visc[1]) * v - grav            # 扣掉速度项和重力
    lo_all = math.floor(ang[ok].min() / a.bin) * a.bin
    hi_all = math.ceil(ang[ok].max() / a.bin) * a.bin
    edges = np.arange(lo_all, hi_all, a.bin)
    rows = []
    for lo in edges:
        kp = ok & (v > 0) & (ang >= lo) & (ang < lo + a.bin)
        kn = ok & (v < 0) & (ang >= lo) & (ang < lo + a.bin)
        up = p0[kp].mean() if kp.sum() > 10 else np.nan
        dn = p0[kn].mean() if kn.sum() > 10 else np.nan
        rows.append((lo + a.bin / 2, up, dn))
    rows = np.array(rows)
    c, up, dn = rows[:, 0], rows[:, 1], rows[:, 2]
    both = ~np.isnan(up) & ~np.isnan(dn)
    if a.fit_spring:
        k, c0 = np.polyfit(c[both], (up[both] + dn[both]) / 2, 1)
    else:
        k, c0 = ff.get("spring", 0.0), 0.0
    print(f"{Path(a.csv).name}：{j.label}，用 ≥{a.min_speed:g}°/s 的匀速段")
    print(f"  中值（两方向平均，已扣速度项/重力）：" + "  ".join(f"{x:+.0f}°:{(u + w) / 2:+.0f}" for x, u, w in zip(c[both], up[both], dn[both])))
    print(f"  回中系数 spring = {k:.2f} PWM/°（记录里用的 {ff.get('spring', 0.0):g}）" + (f"，常数 {c0:+.0f}" if a.fit_spring else ""))
    need_up = up - k * c - c0
    need_dn = -(dn - k * c - c0)
    bu, bd = np.nanmedian(need_up), np.nanmedian(need_dn)
    print(f"  基准摩擦 fric = {bu:.0f},{bd:.0f}（记录里用的 {ff.get('fric')}）")
    out = []
    for need, b in ((need_up, bu), (need_dn, bd)):
        pts = []
        for x, n in zip(c, need):
            if np.isnan(n):
                continue
            e = n - b
            e = e if abs(e) < 150 else math.copysign(150 + 0.8 * (abs(e) - 150), e)
            pts.append(f"{x:g}:{5 * round(e / 5):g}")
        out.append(",".join(pts))
    print("  各箱需要的摩擦（往正）：" + " ".join(f"{x:+.0f}:{n:.0f}" for x, n in zip(c, need_up) if not np.isnan(n)))
    print("  各箱需要的摩擦（往负）：" + " ".join(f"{x:+.0f}:{n:.0f}" for x, n in zip(c, need_dn) if not np.isnan(n)))
    print(f'  --spring-ff {k:.2f} --fric-ff "{bu:.0f},{bd:.0f}" --fric-map="{out[0]}|{out[1]}"')


if __name__ == "__main__":
    main()
