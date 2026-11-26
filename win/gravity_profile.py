"""重力辨识：从一次 sweep 记录里按角度求“往上、往下运动时 PWM 的平均”，分出重力和摩擦。

往正、往负匀速经过同一角度时：PWM_正 = 重力 + 摩擦正，PWM_负 = 重力 − 摩擦负（已扣掉速度项）。
  中值 (PWM_正 + PWM_负)/2 = 重力 + 常数（两方向摩擦之差的一半，和姿态无关）
  半差 (PWM_正 − PWM_负)/2 = 平均摩擦
同一个关节在不同姿态（--pose）下各跑一次，比较“中值”的变化，就是重力随其他关节角度的变化。

    python gravity_profile.py ..\\logs\\run_shoulder_pitch_sweep_xxx.csv
    python gravity_profile.py 记录1.csv 记录2.csv ...     # 多个记录并排比较中值
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import arm_protocol as proto  # noqa: E402
from analyze_run import hw_time, load  # noqa: E402


def profile(csv_path: Path, bin_deg: float = 10.0):
    meta, data = load(csv_path)
    joints = {j.name: j for j in proto.joints_for(meta)}
    j = joints[meta["joint"]]
    cpd = 1.0 / j.deg_per_count
    d = data[j.reply_id]
    base = (meta["joints"].get(j.name) or {}).get("base_deg") or 0.0
    ang = d["pos"] / cpd + base
    vref = d["v_ff"] * 64 / cpd
    pwm = d["pwm_est"]
    th = hw_time(d, d["t"])
    vw = (np.interp(th + 0.05, th, ang) - np.interp(th - 0.05, th, ang)) / 0.1
    ff = meta.get("ff", {}).get(j.name, {})
    visc = ff.get("visc", [0.0, 0.0])
    # 只用匀速段（参考速度达到该段峰值）、且实际在朝参考方向动（排除卡住）
    cru = np.zeros(len(vref), bool)
    mv = np.where(np.abs(vref) > 0.5)[0]
    for sg in np.split(mv, np.where(np.diff(mv) > 1)[0] + 1) if len(mv) else []:
        pk = np.abs(vref[sg]).max()
        if pk > 15:
            cru[sg[np.abs(np.abs(vref[sg]) - pk) < 0.5]] = True
    ok = cru & (np.abs(vw) > 5) & (np.sign(vw) == np.sign(vref))
    pwm_v = pwm - np.where(vref > 0, visc[0], visc[1]) * vref        # 扣掉速度项（按参考速度）
    lo_all, hi_all = np.floor(ang[ok].min() / bin_deg) * bin_deg if ok.any() else 0, ang[ok].max() if ok.any() else 0
    rows = []
    for lo in np.arange(lo_all, hi_all, bin_deg):
        kp = ok & (vref > 0) & (ang >= lo) & (ang < lo + bin_deg)
        kn = ok & (vref < 0) & (ang >= lo) & (ang < lo + bin_deg)
        if kp.sum() < 10 or kn.sum() < 10:
            continue
        up, dn = pwm_v[kp].mean(), pwm_v[kn].mean()
        c = lo + bin_deg / 2
        model = ff.get("grav", 0.0) * math.sin(math.radians(c - ff.get("grav_zero", 0.0))) if ff.get("grav") else 0.0
        rows.append((c, up, dn, (up + dn) / 2, (up - dn) / 2, model))
    # 测试期间其他关节在哪（相对机械零点）
    segs = [e for e in meta["events"] if e["event"] == "segment"]
    t_test = [e["t"] for e in segs if e["type"] in ("Move", "Step")]
    t0, t1 = (min(t_test), max(t_test)) if t_test else (d["t"][0], d["t"][-1])
    pose = {}
    for name, info in meta["joints"].items():
        if name == j.name or info.get("origin_deg") is None:
            continue
        dd = data.get(int(info["reply_id"], 16))
        if dd is None:
            continue
        m = (dd["t"] >= t0) & (dd["t"] <= t1)
        jj = joints[name]
        pose[name] = float(np.mean(dd["pos"][m]) * jj.deg_per_count + (info.get("base_deg") or 0.0))
    return meta, j, rows, pose


def main():
    paths = [Path(p) for p in sys.argv[1:]]
    if not paths:
        raise SystemExit(__doc__)
    joints = {j.name: j for j in proto.load_joints()}
    results = []
    for p in paths:
        meta, j, rows, pose = profile(p)
        results.append((p, j, rows, pose))
        print(f"\n{p.name}：{j.label}；其他关节姿态：" + "、".join(f"{joints[n].label} {a:+.0f}°" for n, a in pose.items()))
        print("  角度    往正PWM  往负PWM   中值(重力+常数)  半差(摩擦)  重力模型   中值−模型")
        for c, up, dn, mid, half, model in rows:
            print(f"  {c:+5.0f}°  {up:+7.0f}  {dn:+7.0f}   {mid:+8.0f}         {half:6.0f}     {model:+6.0f}    {mid - model:+6.0f}")
    if len(results) > 1:
        print("\n各记录“中值”并排（同一关节，看重力随姿态怎么变）：")
        cs = sorted({round(c) for _, _, rows, _ in results for c, *_ in rows})
        print("  角度   " + "  ".join(f"{p.stem[-6:]:>8s}" for p, *_ in results))
        for c in cs:
            vals = []
            for _, _, rows, _ in results:
                v = [mid for cc, _, _, mid, _, _ in rows if round(cc) == c]
                vals.append(f"{v[0]:+8.0f}" if v else "      --")
            print(f"  {c:+5d}°  " + "  ".join(vals))


if __name__ == "__main__":
    main()
