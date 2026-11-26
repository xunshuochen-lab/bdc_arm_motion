"""分析 arm_test.py 的一次记录：画图 + 每段指标。需要 numpy / matplotlib。

    python analyze_run.py                 # 分析 logs 里最新的一次
    python analyze_run.py logs\\run_xxx.csv
    python analyze_run.py --joint shoulder_pitch --show    # 某个关节最新的一次，画完直接打开图
"""
from __future__ import annotations

import argparse
import csv
import json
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

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei"]
plt.rcParams["axes.unicode_minus"] = False
LOG_DIR = HERE.parent / "logs"


def load(csv_path: Path):
    meta = json.loads(csv_path.with_suffix(".json").read_text(encoding="utf-8"))
    rows = {}
    with open(csv_path, encoding="utf-8") as f:
        r = csv.DictReader(f)
        fields = r.fieldnames or []
        for row in r:
            rows.setdefault(int(row["id"], 16), []).append(row)
    cols = ("t", "hw_us", "raw", "speed", "err", "integ", "p_ref", "v_ff", "pwm_ff", "pos", "pwm_est")
    cols += tuple(c for c in ("stick", "stick_pwm", "cand", "carry_pwm") if c in fields)   # 2026-11-18 起的记录多这四列（卡住救援状态）
    data = {rid: {c: np.array([float(x[c]) for x in v]) for c in cols} for rid, v in rows.items()}
    for d in data.values():                     # --reset-i 发的清积分哨兵不是速度
        d["v_ff"][d["v_ff"] == proto.INTEGRAL_RESET_VFF] = 0
    return meta, data


def step_metrics(t, pos, ref_before, target, t_s, t_e):
    m = (t >= t_s) & (t < t_e)
    tt, y = t[m] - t_s, pos[m]
    d = target - ref_before
    out = {"step": d}
    if abs(d) < 1e-6 or len(y) < 5:
        return out
    s = np.sign(d)
    prog = (y - ref_before) * s / abs(d)
    out["overshoot_%"] = max(0.0, (prog.max() - 1.0) * 100)
    i10 = np.argmax(prog >= 0.1) if (prog >= 0.1).any() else None
    i90 = np.argmax(prog >= 0.9) if (prog >= 0.9).any() else None
    out["rise_s"] = (tt[i90] - tt[i10]) if i10 is not None and i90 is not None else float("nan")
    band = max(0.3, 0.05 * abs(d))
    outside = np.abs(y - target) > band
    out["settle_s"] = tt[np.where(outside)[0][-1]] if outside.any() and outside[-1] == False else (
        float("nan") if outside.any() else 0.0)
    tail_len = min(1.0, 0.4 * tt[-1])               # 每段末尾 1 s 或 40%，取短的
    tail = tt > tt[-1] - tail_len
    out["final_err"] = float(np.mean(y[tail] - target))
    out["ripple_pp"] = float(np.ptp(y[tail]))
    return out


def hw_time(d, t):
    """用分析盒逐帧的硬件时间戳求导（同一批收到的回包主机时间相同）；不可用时退回主机时间。"""
    hw = d["hw_us"].astype(np.int64)
    dh = np.diff(hw) % (1 << 32)
    th = np.r_[0, np.cumsum(dh)] / 1e6 + t[0]
    if len(th) > 1 and np.all(np.diff(th) > 0):
        return th
    return t + np.arange(len(t)) * 1e-6


def pick_log(args) -> Path:
    if args.csv:
        return Path(args.csv)
    pattern = f"run_{args.joint}_*.csv" if args.joint else "run_*.csv"
    logs = [p for p in (LOG_DIR / f"arm{args.arm}" if args.arm != "1" else LOG_DIR).glob(pattern)
            if p.with_suffix(".json").exists()]          # 只要原始记录（有同名 json）；*_lowspeed.csv 之类的分析结果不算
    if not logs:
        raise SystemExit(f"logs 里没有 {pattern}")
    return max(logs, key=lambda p: p.stat().st_mtime)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("csv", nargs="?", help="记录文件；不给就用最新的一次")
    ap.add_argument("--joint", help="不给 csv 时，取这个关节最新的一次（如 shoulder_pitch）")
    ap.add_argument("--show", action="store_true", help="画完用系统看图程序打开")
    ap.add_argument("--arm", choices=["1", "2", "3", "4", "23", "24"], default="1", help="不给 csv 时在哪只手臂的记录里找（N = logs/armN）")
    args = ap.parse_args()
    csv_path = pick_log(args)
    meta, data = load(csv_path)
    if meta.get("test") in ("multi", "show"):   # 多关节 / 编排记录：换成每个关节一栏的分析
        from analyze_multi import analyze
        return analyze(csv_path, args.show)
    joints = {j.name: j for j in proto.joints_for(meta)}
    j = joints[meta["joint"]]
    homed = meta.get("home", [])

    def base_of(name):          # 会话零点在测试坐标里的位置（回零的关节相对机械零点）；旧记录没有，按 0
        return (meta.get("joints", {}).get(name) or {}).get("base_deg") or 0.0

    cpd = 1.0 / j.deg_per_count
    d = data[j.reply_id]
    t = d["t"]
    base = base_of(j.name)
    pos, ref = d["pos"] / cpd + base, d["p_ref"] / cpd + base
    spd = d["speed"] * 64 / cpd
    vff = d["v_ff"] * 64 / cpd
    th = hw_time(d, t)
    v_enc = np.gradient(pos, th)
    v_enc = np.convolve(v_enc, np.ones(5) / 5, mode="same")
    # 20 ms 窗口差分速度（硬件时间戳），用来判断"卡住"和速度波动
    v_win = (np.interp(th + 0.01, th, pos) - np.interp(th - 0.01, th, pos)) / 0.02
    segs = [e for e in meta["events"] if e["event"] == "segment"]
    end = ("中止：" + meta["abort"] if meta.get("abort")
           else "取消：" + meta["cancel"] if meta.get("cancel") else "正常结束")
    a = meta.get("args", {})
    ffs = "，".join(f"{lab} {a[k]}" for k, lab in (("fric_ff", "摩擦"), ("fric_ramp", "摩擦渐变°/s"), ("visc_ff", "速度"), ("spring_ff", "回中"),
                                                   ("grav_ff", "重力"), ("damp_ff", "阻尼"), ("stiction_ff", "起步"),
                                                   ("kp_ff", "位置项"), ("hold_assist", "停住补偿"))
                   if a.get(k) not in (None, 0, 0.0, "0"))
    if a.get("reset_i"):
        ffs = (ffs + "，" if ffs else "") + "每段清积分"
    if "ff" in meta:                            # 新记录：直接记了每个关节实际用的补偿参数
        def fmt(d):
            keys = (("fric", "摩擦"), ("fric_ramp", "摩擦渐变°/s"), ("visc", "速度"), ("grav", "重力"), ("grav_zero", "重力零角"), ("stick_ramp", "起步渐增s"),
                    ("spring", "回中"), ("damp", "阻尼"), ("stiction", "起步"), ("kp", "位置项"), ("hold_assist", "停住补偿"))
            out = [f"{lab} {','.join(f'{x:g}' for x in d[k]) if isinstance(d[k], list) else d[k]}"
                   for k, lab in keys if d.get(k) not in (None, 0, 0.0, [0.0, 0.0], [0, 0])]
            if d.get("fric_map") and any(d["fric_map"]):
                out.append("位置摩擦表 " + " | ".join(",".join(f"{x:g}:{y:g}" for x, y in t) for t in d["fric_map"]))
            return "，".join(out + (["每段清积分"] if d.get("reset_i") else []))
        ffs = fmt(meta["ff"].get(meta["joint"], {})) if meta["joint"] in meta["ff"] else ""
        others = {n: fmt(d) for n, d in meta["ff"].items() if n != meta["joint"]}
        if others:
            ffs += "；其他关节：" + "；".join(f"{joints[n].label} {t}" for n, t in others.items())
    print(f"{csv_path.name}：{j.label}，测试 {meta['test']}，增益 {meta['gains']}，"
          f"V_ff {'开' if meta.get('vff', True) else '关'}，PWM 前馈：{ffs or '无'}，{end}")
    if homed:
        print("回零：" + "、".join(f"{joints[n].label}（上电时 {base_of(n):+.1f}°）" for n in homed)
              + "；角度相对机械零点")
    print(f"发送：{meta['timing']}")

    # 每段指标
    ref_prev = base
    if meta["test"] == "steps":
        print(f"{'段':>3} {'阶跃':>7} {'超调%':>6} {'上升s':>6} {'调节s':>6} {'静差°':>7} {'末1s峰峰°':>9} {'积分范围':>12}")
    for k, e in enumerate(segs):
        t_s = e["t"]
        t_e = segs[k + 1]["t"] if k + 1 < len(segs) else t[-1]
        m = (t >= t_s) & (t < t_e)
        if e["type"] == "Step":
            r = step_metrics(t, pos, ref_prev, e["target"], t_s, t_e)
            print(f"{k + 1:3d} {r['step']:+7.2f} {r.get('overshoot_%', float('nan')):6.1f} {r.get('rise_s', float('nan')):6.3f} "
                  f"{r.get('settle_s', float('nan')):6.2f} {r.get('final_err', float('nan')):+7.3f} "
                  f"{r.get('ripple_pp', float('nan')):9.3f} {int(d['integ'][m].min()):6d}..{int(d['integ'][m].max()):5d}")
        elif e["type"] == "Move" and m.any() and abs(e["target"] - ref_prev) > 0.05:
            cruise = m & (np.abs(vff) > 0.8 * np.abs(vff[m]).max()) if np.abs(vff[m]).max() > 0 else m
            if cruise.any():
                cmd = np.mean(vff[cruise])
                stop = np.mean(np.abs(v_win[cruise]) < 0.2 * abs(cmd)) * 100     # "卡住"的时间比例
                ripple = np.std(v_win[cruise]) / abs(cmd) * 100 if cmd else float("nan")
                print(f"{k + 1:3d} {e['label']}：巡航 实际 {np.mean(v_win[cruise]):+6.1f}°/s / 指令 {cmd:+6.1f}°/s，"
                      f"卡住 {stop:4.1f}%，速度波动 {ripple:4.0f}%，平均 PWM {np.mean(d['pwm_est'][cruise]):+6.0f}"
                      f"（积分 {np.mean(d['integ'][cruise]):+5.0f}），跟踪误差 {np.mean(pos[cruise] - ref[cruise]):+5.2f}° "
                      f"最大 {np.max(np.abs(pos[cruise] - ref[cruise])):.2f}°")
        if "target" in e:
            ref_prev = e["target"]
    for e in meta["events"]:
        if e["event"] == "measured":
            print(f"标定点：目标 {e['target']:+6.1f}°，编码器 {e['encoder_deg']:+7.2f}°，raw {e['raw']}，实测输入 {e['answer']!r}")

    others = [(rid, v) for rid, v in data.items() if rid != j.reply_id]
    fig, ax = plt.subplots(5, 1, figsize=(14, 13), sharex=True)
    ax[0].plot(t, ref, "k--", lw=1, label="P_ref"); ax[0].plot(t, pos, lw=1, label="实际（编码器）")
    ax[0].set_ylabel(f"{j.label} 角度 °（{'相对机械零点' if j.name in homed else '相对上电位置'}）")
    ax[0].legend(fontsize=8)
    ax[1].plot(t, vff, "k--", lw=1, label="V_ff"); ax[1].plot(t, v_enc, lw=0.7, label="编码器差分速度")
    ax[1].plot(t, spd, lw=0.8, label="回包 PLL 速度"); ax[1].set_ylabel("°/s"); ax[1].legend(fontsize=8)
    ax[2].plot(t, d["pwm_est"], lw=0.8, label="输出 PWM（复原）"); ax[2].plot(t, d["integ"], lw=0.8, label="积分")
    ax[2].set_ylabel("PWM"); ax[2].legend(fontsize=8)
    ax[3].plot(t, d["err"], lw=0.7); ax[3].set_ylabel("PI 误差 raw")
    for rid, v in others:
        jj = next(x for x in joints.values() if x.reply_id == rid)
        ax[4].plot(v["t"], v["pos"] * jj.deg_per_count + base_of(jj.name), lw=0.7,
                   label=jj.label if jj.name in homed else f"{jj.label}（相对上电位置）")
    ax[4].set_ylabel("其他关节 °"); ax[4].legend(fontsize=8, ncol=4)
    for a in ax:
        a.grid(alpha=0.3)
        for e in segs:
            a.axvline(e["t"], color="gray", lw=0.4, alpha=0.5)
    ax[-1].set_xlabel("s")
    fig.suptitle(f"{csv_path.name}  增益 {meta['gains']}", fontsize=10)
    plt.tight_layout()
    out = csv_path.with_suffix(".png")
    plt.savefig(out, dpi=75)
    print(f"图：{out}")
    if args.show:
        os.startfile(out)                   # Windows：用默认看图程序打开


if __name__ == "__main__":
    main()
