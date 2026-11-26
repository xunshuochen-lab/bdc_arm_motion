"""编码器检查：从逐帧记录里找编码器读数的异常，按位置列出来。

用法（推荐：断开电机电源 VM，只留逻辑电，用手慢慢转关节）：
  1. MCU 断电重启，断开 VM
  2. python arm_tool.py monitor --rate 200 --log
     用手把关节从一端慢慢转到另一端、再转回来，来回 3~4 趟（每趟 5 s 左右）；
     在怀疑的位置和正常的位置各停 2~3 s；按 q 退出
  3. python encoder_check.py ../logs/monitor_YYYYMMDD_HHMMSS.csv --joint forearm --focus 29497

也能读 arm_test.py 的运行记录（run_*.csv），但电机在推时卡顿/冲出也会被当成"异常"，只能参考。

查的东西（手转时都不该出现）：
  尖刺   某一帧读数突然偏开又回来（坏读数）：读数 - 前后 5 帧中位数 > --spike count
  台阶   某一帧的变化量和前后明显不一致（码值跳变）
  超速   一帧内变化换算 > --max-dps（手转不可能这么快）
  固件速度异常  回包里的固件速度很大，但读数几乎没动（800 Hz 里有坏读数、200 Hz 的记录没采到）
  静止噪声  停住时读数的抖动（按位置比较；某个位置明显大 → 那里磁场/安装有问题）
"""

from __future__ import annotations

import argparse
import json
import csv
import sys
from pathlib import Path

import numpy as np

import arm_protocol as proto

for s in (sys.stdout, sys.stderr):
    s.reconfigure(encoding="utf-8")


def load(path: Path, rid: str):
    with open(path, encoding="utf-8") as f:
        rows = [r for r in csv.DictReader(f) if r["id"] == rid]
    if not rows:
        raise SystemExit(f"{path.name} 里没有 {rid} 的回包")
    k_raw = "angle_raw" if "angle_raw" in rows[0] else "raw"
    k_spd = "speed_raw" if "speed_raw" in rows[0] else "speed"
    raw = np.array([int(r[k_raw]) for r in rows])
    spd = np.array([float(r[k_spd]) for r in rows])
    hw = np.array([int(r["hw_us"]) for r in rows], dtype=np.int64)
    t = np.r_[0, np.cumsum(np.diff(hw) % (1 << 32))] / 1e6
    return t, raw, spd


def runs(mask: np.ndarray):
    """mask 里连续为 True 的 (起, 止) 下标对。"""
    idx = np.where(mask)[0]
    if not len(idx):
        return []
    cut = np.where(np.diff(idx) > 1)[0]
    return list(zip(idx[np.r_[0, cut + 1]], idx[np.r_[cut, len(idx) - 1]]))


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("log", type=Path)
    ap.add_argument("--joint", default="forearm")
    ap.add_argument("--focus", type=int, help="重点看的编码器原始值（如 29497），表里标出它附近 ±5°")
    ap.add_argument("--spike", type=float, default=25.0,
                    help="尖刺/台阶阈值下限 count（默认 25 ≈ 0.27°；实际取它和 5 倍读数噪声中较大的）")
    ap.add_argument("--max-dps", type=float, default=400.0, help="一帧变化换算超过它算超速（默认 400°/s）")
    ap.add_argument("--bin-deg", type=float, default=2.0, help="按位置统计的箱宽 °")
    ap.add_argument("--list", type=int, default=30, help="最多逐条列出多少个异常")
    a = ap.parse_args()

    mp = a.log.with_suffix(".json")
    meta = json.loads(mp.read_text(encoding="utf-8")) if mp.exists() else None
    j = {x.name: x for x in proto.joints_for(meta)}[a.joint]
    rid = f"0x{j.reply_id:03X}"
    cpd = 1.0 / j.deg_per_count
    t, raw, spd = load(a.log, rid)
    n = len(raw)
    pos = raw[0] + np.r_[0, np.cumsum((np.diff(raw) + 16384) % 32768 - 16384)]       # 展开（15 位回绕）
    deg = lambda p: ((p - j.zero_raw + 16384) % 32768 - 16384) / cpd                 # 相对机械零点

    dt = np.r_[np.median(np.diff(t)), np.diff(t)]
    d = np.r_[0, np.diff(pos)]
    print(f"{a.log.name}：{j.label} {rid}，{n} 帧，{t[-1]:.1f} s，帧间隔 p50 {np.median(dt) * 1e3:.2f} ms")
    print(f"读数范围 raw {raw.min()}..{raw.max()}；走过的角度 {deg(pos).min():+.1f}..{deg(pos).max():+.1f}°"
          f"（零点 {j.zero_raw}）")
    if a.focus is not None:
        print(f"重点位置 raw {a.focus} = {deg(np.array([a.focus]))[0]:+.1f}°")

    # 前后 5 帧中位数（匀速段中位数就是中间值，残差≈0）
    pad = np.r_[np.full(2, pos[0]), pos, np.full(2, pos[-1])]
    med = np.median(np.lib.stride_tricks.sliding_window_view(pad, 5), axis=1)
    res = pos - med
    dmed = np.median(np.lib.stride_tricks.sliding_window_view(np.r_[np.zeros(5), d, np.zeros(5)], 11), axis=1)
    host_dps = np.abs(d) / np.maximum(dt, 1e-4) / cpd
    fw_dps = np.abs(spd) * proto.SPEED_RAW_COUNTS_PER_S / cpd
    # 0.1 s 平滑后的速度（前后各 10 帧均值之差）：判静止、比固件速度
    sm = np.convolve(np.r_[np.full(10, pos[0]), pos, np.full(10, pos[-1])], np.ones(21) / 21, mode="valid")
    t_pad = np.r_[np.full(10, t[0]), t, np.full(10, t[-1])]
    span = np.maximum(t_pad[20:] - t_pad[:-20], 1e-3)
    v_sm = np.abs(np.convolve(np.r_[np.zeros(10), d, np.zeros(10)], np.ones(21), mode="valid")) / span / cpd

    mad = lambda x: 1.4826 * np.median(np.abs(x - np.median(x)))
    sig = mad(d - dmed) / np.sqrt(2)          # 读数噪声 σ（帧差噪声 = √2 σ；运动中中位数残差常为 0，不能用来估噪声）
    thr_r, thr_d = max(a.spike, 5 * sig), max(a.spike, 5 * np.sqrt(2) * sig)
    print(f"读数噪声 σ ≈ {sig:.1f} count（{sig / cpd:.2f}°）→ 尖刺阈值 {thr_r:.0f}，台阶阈值 {thr_d:.0f} count")
    spike = (np.abs(res) > thr_r) & (np.sign(np.r_[d[1:], 0]) == -np.sign(d)) & (np.abs(d) > thr_r)
    step = (np.abs(d - dmed) > thr_d) & ~spike & ~np.r_[False, spike[:-1]]
    fast = host_dps > a.max_dps
    fwbad = (fw_dps > 50) & (v_sm < 5)
    kinds = {"尖刺": spike, "台阶": step, "超速": fast, "固件速度异常": fwbad}

    print("\n异常统计：" + "，".join(f"{k} {m.sum()} 次" for k, m in kinds.items()))
    events = sorted((i, k) for k, m in kinds.items() for i in np.where(m)[0])
    for i, k in events[:a.list]:
        lo, hi = max(0, i - 3), min(n, i + 4)
        print(f"  {t[i]:8.3f}s {k:6s} 在 {float(deg(med[i])):+6.1f}°（raw ≈{int(med[i]) % 32768:5d}）  读数 "
              + " ".join(f"{x:5d}" for x in raw[lo:hi]) + f"   固件速度 {spd[i]:+.0f}")
    if len(events) > a.list:
        print(f"  ……还有 {len(events) - a.list} 个（--list 调大可看全）")

    # 静止段噪声
    still = [(s, e) for s, e in runs(v_sm < 2.0) if t[e] - t[s] >= 0.3]
    if still:
        print(f"\n静止段（≥0.3 s，共 {len(still)} 段，最多列 {a.list} 段）读数抖动：")
        for s, e in still[:a.list]:
            seg = pos[s:e + 1]
            print(f"  {t[s]:7.2f}–{t[e]:7.2f}s  raw ≈{int(np.median(raw[s:e + 1])):5d}（{float(deg(np.median(seg))):+6.1f}°）"
                  f"  标准差 {seg.std():4.1f} count  峰峰 {np.ptp(seg):3.0f} count")

    # 按位置分箱
    a_deg = deg(med)                     # 按前后几帧的中位数分箱：坏读数算在关节实际所在的位置
    edges = np.arange(np.floor(a_deg.min() / a.bin_deg) * a.bin_deg, a_deg.max() + a.bin_deg, a.bin_deg)
    which = np.digitize(a_deg, edges) - 1
    fdeg = deg(np.array([a.focus]))[0] if a.focus is not None else None
    print(f"\n按位置（{a.bin_deg:g}° 一箱）：帧数 / 经过次数 / 残差最大 count / 尖刺 / 台阶 / 超速 / 固件速度异常")
    for b in range(len(edges) - 1):
        k = which == b
        if not k.any():
            continue
        passes = len(runs(k))
        mark = " ◀ 重点" if fdeg is not None and abs(edges[b] + a.bin_deg / 2 - fdeg) <= 5 else ""
        flags = [int((m & k).sum()) for m in kinds.values()]
        bad = " !!" if any(flags) else ""
        print(f"  {edges[b]:+6.1f}..{edges[b] + a.bin_deg:+6.1f}°  {k.sum():5d} / {passes:3d} / {np.abs(res[k]).max():4.0f} / "
              + " / ".join(f"{x:3d}" for x in flags) + bad + mark)
    return 0


if __name__ == "__main__":
    sys.exit(main())
