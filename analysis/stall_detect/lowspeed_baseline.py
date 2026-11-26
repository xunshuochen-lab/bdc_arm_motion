"""离线分析（只读实机记录，不改程序和参数）：胸前乱动七次实机记录的低速基线。

    python lowspeed_baseline.py            # → baseline.csv（全部行）、baseline.md（报告）

定义（都只看乱动段：轨迹时间 4.4～24.4 s，进出胸前的过渡不算）：
- 伺服滞后：每次、每个关节先求“参考往后挪多少最贴实际”（0～100 ms），后面都拿挪后的参考来比。
  不扣的话，换向、起步时正常的滞后也会算成“跟不动”（假手臂没有摩擦，偏快版 5～30°/s 也会算出 40～50%）。
- 参考速度 VR：挪后的参考位置对时间求导（±10 ms）。
- 跟随比：以该时刻为中心取一个窗，窗长 T = 1.5° / |VR|（限制在 0.06～0.30 s），
  跟随比 = 窗内实际沿指令方向走的角度 / 窗内参考走的角度。参考在窗内至少走 0.3° 才算有效。
  这样慢速时窗长、快速时窗短，窗内参考位移约 1.5°，是肘编码器静止噪声（标准差约 0.1°）的十几倍。
- 跟不动：跟随比 < 0.3。停顿 = 连续跟不动 ≥ 0.04 s 的一段。
- 分类（每个采样点）：
    有意停住  参考 |VR| < 2°/s 连续 ≥ 0.25 s
    换向      参考速度过零（或短暂 < 2°/s 不到 0.25 s）前后 ±0.15 s
    起停      有意停住的前后 0.15 s
    匀速      ±0.08 s 内参考方向不变、|VR| 变化不超过 25%（或 3°/s）
    加减速    其余在动的点
- 速度档按 |VR|：5～15、15～30、30～60、60～100°/s（2～5°/s 太慢不分档，> 100 另记）。
- 脱卡：一段停顿结束后 0.2 s 内，沿指令方向的最大实测速度（±15 ms 差分）；
  一跳 = 从停顿结束到实测速度回落到参考速度以下（最多 0.2 s）走过的角度。只统计停顿结束后参考继续同方向走 ≥ 0.1 s 的。
"""
from __future__ import annotations

import csv
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(ROOT / "win"))
import arm_protocol as proto  # noqa: E402
from analyze_run import load, hw_time  # noqa: E402

LOGS = ROOT / "logs" / "arm24"
RUNS = [  # (记录, 版本, 当时两只肘的卡住救援)
    ("20261106_154456", "偏慢", "右肘 1100/300、0.1 s；原地不动判卡；无超速刹车"),
    ("20261106_172655", "偏慢", "右肘 1500/200、0.06 s + 超速刹车；原地不动判卡"),
    ("20261106_174736", "偏慢", "同上 + 左肘超速刹车；加了按落后判卡（> 3°、速度 < 参考一半）"),
    ("20261106_172738", "偏快", "右肘 1500/200、0.06 s + 超速刹车；原地不动判卡"),
    ("20261106_174819", "偏快", "同上 + 左肘超速刹车；加了按落后判卡"),
    ("20261107_171949", "偏快", "同 11-06 17:48"),
    ("20261107_172035", "偏快", "同 11-06 17:48"),
    ("fake/20261106_173722", "偏慢", "对照：假手臂（没有摩擦和齿轮间隙，滞后约 75 ms），同一份编排"),
    ("fake/20261106_173758", "偏快", "对照：假手臂，同一份编排"),
]
T_RAND = (4.4, 24.4)
BINS = [(5, 15), (15, 30), (30, 60), (60, 100)]
DT = 0.005
PAD = 0.6
CATS = ["匀速", "加减速", "换向", "起停"]
KEY = ["a2_elbow", "a4_elbow", "a4_upper_arm"]


def runs_of(mask):
    out, i, n = [], 0, len(mask)
    while i < n:
        if mask[i]:
            q = i
            while q < n and mask[q]:
                q += 1
            out.append((i, q))
            i = q
        else:
            i += 1
    return out


def analyze_joint(meta, data, j, ts):
    d = data[j.reply_id]
    base = (meta["joints"].get(j.name) or {}).get("base_deg") or 0.0
    th = hw_time(d, d["t"])
    tt = np.arange(ts + T_RAND[0] - PAD, ts + T_RAND[1] + PAD, DT)
    A = np.interp(tt, th, d["pos"] * j.deg_per_count + base)
    R = np.interp(tt, th, d["p_ref"] * j.deg_per_count + base)
    n = len(tt)
    core0 = (tt >= ts + T_RAND[0]) & (tt < ts + T_RAND[1])
    # 伺服滞后：参考往后挪多少最贴实际（0～100 ms）。后面都拿挪后的参考比，换向、起步时正常的滞后不算“跟不动”
    best, tau = None, 0
    for sh in range(0, 21):
        Rs = np.r_[np.full(sh, R[0]), R[:n - sh]]
        e = float(np.mean((A[core0] - Rs[core0]) ** 2))
        if best is None or e < best:
            best, tau = e, sh
    R_raw = R                                       # 当拍实际下发的参考（判断“当时还该不该推”要看它）
    R = np.r_[np.full(tau, R[0]), R[:n - tau]]
    VR = np.zeros(n)
    VR[2:-2] = (R[4:] - R[:-4]) / (4 * DT)
    aV = np.abs(VR)
    sg = np.sign(VR)
    core = (tt >= ts + T_RAND[0]) & (tt < ts + T_RAND[1])
    # 跟随比（自适应窗）
    h = np.clip(np.round(np.clip(0.75 / np.maximum(aV, 1e-6), 0.03, 0.15) / DT).astype(int), 6, 30)
    idx = np.arange(n)
    lo, hi = np.clip(idx - h, 0, n - 1), np.clip(idx + h, 0, n - 1)
    dA, dR = A[hi] - A[lo], R[hi] - R[lo]
    valid = (dR * sg >= 0.3)
    ratio = np.where(valid, dA * sg / np.where(valid, np.abs(dR), 1.0), np.nan)
    # 分类
    low = aV < 2.0
    hold = np.zeros(n, bool)
    near_rev = np.zeros(n, bool)
    near_hold = np.zeros(n, bool)
    k15, k8 = int(0.15 / DT), int(0.08 / DT)
    for a, b in runs_of(low):
        if (b - a) * DT >= 0.25:
            hold[a:b] = True
            near_hold[max(0, a - k15):a] = True
            near_hold[b:min(n, b + k15)] = True
        else:
            near_rev[max(0, a - k15):min(n, b + k15)] = True
    for i in np.where(np.diff(np.sign(VR)) != 0)[0]:          # 过零（没有低速平台的）
        if not hold[i]:
            near_rev[max(0, i - k15):min(n, i + k15)] = True
    steady = np.zeros(n, bool)
    for i in range(k8, n - k8):
        w = VR[i - k8:i + k8 + 1]
        if aV[i] >= 5 and (w * sg[i] > 0).all() and np.ptp(np.abs(w)) <= max(0.25 * aV[i], 3.0):
            steady[i] = True
    cat = np.full(n, "", dtype=object)
    moving = (aV >= 5) & ~hold
    cat[moving] = "加减速"
    cat[moving & steady] = "匀速"
    cat[moving & near_hold] = "起停"
    cat[moving & near_rev] = "换向"
    stall = moving & valid & (ratio < 0.3)
    V30 = np.zeros(n)
    V30[3:-3] = (A[6:] - A[:-6]) / (6 * DT)
    # 停顿段
    eps = []
    for a, b in runs_of(stall & core):
        if (b - a) * DT < 0.04:
            continue
        med = float(np.median(aV[a:b]))
        cs, cn = np.unique(cat[a:b].astype(str), return_counts=True)
        secs = {}
        for blo, bhi in BINS + [(100, 999)]:
            mb = (aV[a:b] >= blo) & (aV[a:b] < bhi)
            secs[(f"{blo}-{bhi}", "全部")] = mb.sum() * DT
            for c in CATS:
                secs[(f"{blo}-{bhi}", c)] = (mb & (cat[a:b] == c)).sum() * DT
        ep = {"t": tt[a] - ts, "dur": (b - a) * DT, "v": med, "cat": cs[np.argmax(cn)], "ang": float(np.median(A[a:b])), "secs": secs,
              "dir": int(sg[a]), "lag": float(np.max((R[a:b] - A[a:b]) * sg[a])), "peak": np.nan, "peak_ratio": np.nan, "hop": np.nan}
        e2 = min(n - 4, b + int(0.2 / DT))
        s = sg[a]
        if b + int(0.1 / DT) < n and (VR[b:b + int(0.1 / DT)] * s > 2).all():      # 参考继续同方向走
            va = V30[b:e2] * s
            pk = int(np.argmax(va))
            ep["peak"] = float(va[pk])
            ep["peak_ratio"] = float(va[pk] / max(aV[b + pk], 1e-6))
            q = b
            passed = False
            while q < e2:
                if V30[q] * s > aV[q]:
                    passed = True
                elif passed:
                    break
                q += 1
            ep["hop"] = float((A[q] - A[b]) * s) if passed else 0.0
        eps.append(ep)
    rows = []
    for blo, bhi in BINS + [(100, 999)]:
        inb = core & moving & (aV >= blo) & (aV < bhi)
        for c in CATS + ["全部"]:
            m = inb if c == "全部" else inb & (cat == c)
            mv = m & valid
            ee = [e for e in eps if e["secs"].get((f"{blo}-{bhi}", c), 0.0) >= 0.04]       # 在这一档（这一类）里至少停了 0.04 s 的停顿
            pk = [e["peak"] for e in ee if e["peak"] == e["peak"]]
            hp = [e["hop"] for e in ee if e["hop"] == e["hop"]]
            st = mv & stall
            lead = (A - R) * sg                      # > 0：实际在参考前面（沿指令方向）
            rows.append({"bin": f"{blo}-{bhi}", "cat": c, "sec": m.sum() * DT, "sec_valid": mv.sum() * DT,
                         "stall_behind": float((lead[st] < -0.5).mean()) if st.sum() else np.nan,
                         "stall_ahead": float((lead[st] > 0.5).mean()) if st.sum() else np.nan,
                         "stall_behind_raw": float((((A - R_raw) * sg)[st] < -0.5).mean()) if st.sum() else np.nan,
                         "stall_ahead_raw": float((((A - R_raw) * sg)[st] > 0.5).mean()) if st.sum() else np.nan,
                         "err_p95_raw": float(np.percentile(np.abs((A - R_raw)[m]), 95)) if m.sum() else np.nan,
                         "stall_sec": st.sum() * DT,
                         "frac": float(stall[mv].mean()) if mv.sum() else np.nan,
                         "longest": max((e["dur"] for e in ee), default=0.0), "n_eps": len(ee),
                         "med_dur": float(np.median([e["dur"] for e in ee])) if ee else np.nan,
                         "peak_med": float(np.median(pk)) if pk else np.nan, "peak_max": max(pk, default=np.nan),
                         "hop_med": float(np.median(hp)) if hp else np.nan})
    hm = core & hold
    hold_info = {"sec": hm.sum() * DT, "err": float(np.mean(np.abs(A[hm] - R[hm]))) if hm.any() else np.nan,
                 "vrms": float(np.sqrt(np.mean(V30[hm] ** 2))) if hm.any() else np.nan}
    slow = core & ~hold & (aV >= 2) & (aV < 5)
    return rows, eps, hold_info, slow.sum() * DT, tau * DT


def main():
    allrows, alleps, holds, misc = [], [], {}, {}
    labels = {}
    for rid, ver, note in RUNS:
        meta, data = load(LOGS / (f"fake/run_show_{rid[5:]}.csv" if rid.startswith("fake/") else f"run_show_{rid}.csv"))
        segs = [e for e in meta["events"] if e["event"] == "segment"]
        ts = next(e["t"] for e in segs if e["type"] == "TrajLine")
        for j in proto.joints_for(meta):
            d = data.get(j.reply_id)
            base = (meta["joints"].get(j.name) or {}).get("base_deg") or 0.0
            if d is None or np.ptp(d["p_ref"][(d["t"] > ts + 5) & (d["t"] < ts + 24)]) * j.deg_per_count < 1:
                continue
            labels[j.name] = j.label
            rows, eps, hi, slow, tau = analyze_joint(meta, data, j, ts)
            for r in rows:
                allrows.append({"run": rid, "ver": ver, "joint": j.name, **r})
            for e in eps:
                alleps.append({"run": rid, "ver": ver, "joint": j.name, **e})
            holds[(rid, j.name)] = hi
            misc[(rid, j.name)] = (slow, tau)
        print(rid, "done", flush=True)
    with open(HERE / "baseline.csv", "w", newline="", encoding="utf-8-sig") as f:
        w = csv.DictWriter(f, fieldnames=list(allrows[0]))
        w.writeheader()
        w.writerows(allrows)
    with open(HERE / "baseline_stalls.csv", "w", newline="", encoding="utf-8-sig") as f:
        keys = [k for k in alleps[0] if k != "secs"]
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        w.writerows([{k: e[k] for k in keys} for e in alleps])

    def name(rid):
        return "假手臂（对照）" if rid.startswith("fake/") else f"{rid[4:6]}-{rid[6:8]} {rid[9:11]}:{rid[11:13]}"

    def get(rid, jn, b, c):
        return next(r for r in allrows if r["run"] == rid and r["joint"] == jn and r["bin"] == f"{b[0]}-{b[1]}" and r["cat"] == c)

    def cell(r):
        if r["sec_valid"] < 0.15:
            return "—"
        pk = f"{r['peak_max']:.0f}" if r["peak_max"] == r["peak_max"] else "—"
        return f"{r['sec']:.1f} s · {r['frac'] * 100:.0f}% · {r['longest']:.2f} s · {pk}"

    L = ["# 胸前乱动低速基线（离线，七次实机记录）", "",
         "只读记录算出来的，程序和参数没有动。定义见 `lowspeed_baseline.py` 开头；全部数字在 `baseline.csv`（每次 × 关节 × 速度档 × 分类），每一段停顿在 `baseline_stalls.csv`。", "",
         "- 只看乱动段（轨迹时间 4.4～24.4 s）。速度档按参考速度。",
         "- **先扣掉伺服滞后**：每次、每个关节求出“参考往后挪多少最贴实际”，拿挪后的参考来比（各次的滞后见最后一节）。不扣的话，换向和起步时正常的滞后也会算成跟不动。",
         "- **跟不动** = 一个窗（窗内参考约走 1.5°，0.06～0.30 s）里实际沿指令方向走的角度不到参考的三成。**停顿** = 连续跟不动 ≥ 0.04 s。",
         "- 每格四个数：**有效运动秒数 · 跟不动占比 · 最长连续停顿 · 脱卡后峰速（°/s，最大）**。不足 0.15 s 的格子写 —。",
         "- 最长连续停顿、脱卡峰速：取在这一档里至少停了 0.04 s 的停顿（整段时长；跨档的两档都算）。",
         "- 肘编码器静止噪声标准差约 0.1°（峰峰 0.4～0.45°）；5～15°/s 档窗长 0.1～0.3 s。实测速度（±15 ms 差分）的噪声约 5°/s。",
         "- 假手臂对照：同一份编排在假手臂上跑（没有摩擦和齿轮间隙，只有约 75 ms 滞后），用来看这套算法本身会算出多少“跟不动”。", "",
         "## 记录", "", "| 记录 | 版本 | 当时两只肘的卡住救援 |", "| --- | --- | --- |"]
    for rid, ver, note in RUNS:
        L.append(f"| {name(rid)} | {ver} | {note} |")
    L += ["", "偏慢 = `chest_big_slow_1`（慢段 × 0.7、快段 × 1.5，没有速度下限）；偏快 = `chest_big_1`（慢段 × 1.0、快段 × 1.6，每一下有速度下限）。两版幅度相同。", ""]
    for c in ["全部", "匀速", "加减速", "换向", "起停"]:
        L += [f"## {('所有在动的点' if c == '全部' else c)}", ""]
        for jn in KEY:
            L += [f"### {labels[jn]}（{c}）", "", "| 记录 | 版本 | 5～15°/s | 15～30°/s | 30～60°/s | 60～100°/s |", "| --- | --- | --- | --- | --- | --- |"]
            for rid, ver, _ in RUNS:
                L.append(f"| {name(rid)} | {ver} | " + " | ".join(cell(get(rid, jn, b, c)) for b in BINS) + " |")
            L.append("")
    # 停顿形态
    L += ["## 停顿的形态（所有在动的点，按版本合并）", "",
          "看是“大停大冲”还是“小步快跳”：每秒运动里停顿几次、每次多长、脱卡后冲多快、一跳走多少度。只算实机。一段停顿跨两个速度档（各 ≥ 0.04 s）时两档都算。最后两列：跟不动的时间里，实际比参考落后 > 0.5° 的比例 / 超前 > 0.5° 的比例（超前 = 上一跳冲过头，停下来等参考）；一列相对扣掉滞后的参考（评价动作），一列相对当拍实际下发的参考（判断当时还该不该推）。", "",
          "| 关节 | 版本 | 速度档 | 运动秒数 | 停顿次数 | 每秒运动的次数 | 停顿时长 中位 / 最长 | 脱卡峰速 中位 / 最大 | 峰速 ÷ 参考 中位 | 一跳 中位 | 跟不动时 落后 / 超前（相对平移后的参考） | 落后 / 超前（相对当拍下发的参考） |", "| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |"]
    for jn in KEY:
        for ver in ("偏慢", "偏快"):
            for b in BINS:
                rr = [get(rid, jn, b, "全部") for rid, v, _ in RUNS if v == ver and not rid.startswith("fake/")]
                ee = [e for e in alleps if e["joint"] == jn and e["ver"] == ver and not e["run"].startswith("fake/")
                      and e["secs"].get((f"{b[0]}-{b[1]}", "全部"), 0.0) >= 0.04]
                sec = sum(r["sec"] for r in rr)
                if sec < 0.5:
                    continue
                pk = [e["peak"] for e in ee if e["peak"] == e["peak"]]
                pr = [e["peak_ratio"] for e in ee if e["peak_ratio"] == e["peak_ratio"]]
                hp = [e["hop"] for e in ee if e["hop"] == e["hop"]]
                f = lambda x, fmt="{:.0f}": fmt.format(x) if x == x else "—"   # noqa: E731
                L.append(f"| {labels[jn]} | {ver} | {b[0]}～{b[1]} | {sec:.1f} | {len(ee)} | {len(ee) / sec:.1f} | "
                         f"{f(np.median([e['dur'] for e in ee]) if ee else np.nan, '{:.2f}')} / {f(max((e['dur'] for e in ee), default=np.nan), '{:.2f}')} s | "
                         f"{f(np.median(pk) if pk else np.nan)} / {f(max(pk, default=np.nan))} °/s | {f(np.median(pr) if pr else np.nan, '{:.1f}')} 倍 | {f(np.median(hp) if hp else np.nan, '{:.1f}')}° | "
                         f"{sum(r['stall_behind'] * r['stall_sec'] for r in rr if r['stall_sec'] > 0) / max(sum(r['stall_sec'] for r in rr), 1e-9) * 100:.0f}% / "
                         f"{sum(r['stall_ahead'] * r['stall_sec'] for r in rr if r['stall_sec'] > 0) / max(sum(r['stall_sec'] for r in rr), 1e-9) * 100:.0f}% | "
                         f"{sum(r['stall_behind_raw'] * r['stall_sec'] for r in rr if r['stall_sec'] > 0) / max(sum(r['stall_sec'] for r in rr), 1e-9) * 100:.0f}% / "
                         f"{sum(r['stall_ahead_raw'] * r['stall_sec'] for r in rr if r['stall_sec'] > 0) / max(sum(r['stall_sec'] for r in rr), 1e-9) * 100:.0f}% |")
    L += ["", "## 有意停住（参考不动 ≥ 0.25 s）", "", "| 关节 | 记录 | 停住秒数 | 平均离参考 | 停住时实测速度均方根 |", "| --- | --- | --- | --- | --- |"]
    for jn in KEY:
        for rid, ver, _ in RUNS:
            h = holds[(rid, jn)]
            if h["sec"] > 0:
                L.append(f"| {labels[jn]} | {name(rid)}（{ver}） | {h['sec']:.1f} | {h['err']:.1f}° | {h['vrms']:.0f}°/s |")
    L += ["", "## 其余关节（所有在动的点，跟不动占比，按版本合并）", "", "| 关节 | 版本 | 5～15 | 15～30 | 30～60 | 60～100 |", "| --- | --- | --- | --- | --- | --- |"]
    for jn, lab in labels.items():
        if jn in KEY:
            continue
        for ver in ("偏慢", "偏快"):
            cells = []
            for b in BINS:
                rr = [get(rid, jn, b, "全部") for rid, v, _ in RUNS if v == ver and not rid.startswith("fake/")]
                sv = sum(r["sec_valid"] for r in rr)
                cells.append(f"{sum(r['frac'] * r['sec_valid'] for r in rr if r['sec_valid'] > 0) / sv * 100:.0f}%（{sum(r['sec'] for r in rr):.0f} s）" if sv > 0.5 else "—")
            L.append(f"| {lab} | {ver} | " + " | ".join(cells) + " |")
    L += ["", "## 扣掉的伺服滞后（ms）", "", "| 关节 | " + " | ".join(name(rid) + (v if rid.startswith("fake/") else "") for rid, v, _ in RUNS) + " |",
          "| --- |" + " --- |" * len(RUNS)]
    for jn, lab in labels.items():
        L.append(f"| {lab} | " + " | ".join(f"{misc[(rid, jn)][1] * 1000:.0f}" if (rid, jn) in misc else "—" for rid, _, _ in RUNS) + " |")
    (HERE / "baseline.md").write_text("\n".join(L) + "\n", encoding="utf-8")
    print("written", HERE / "baseline.md")


if __name__ == "__main__":
    main()
