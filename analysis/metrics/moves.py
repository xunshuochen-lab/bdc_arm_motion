"""正常速度的编排抖不抖：按“一下动作”评分（2026-11-19）。

    python moves.py                      # 现有全部原速编排的实机记录（正常结束、不含扫描和 ×0.8/×0.6）→ moves_baseline.md
    python moves.py 20261118_151932 …    # 只比这几条记录（记录编号或 csv 路径；写 fake/ 开头的是假手臂记录），打印并存 moves_compare.md

定义（停顿、跟不动沿用 win/analyze_multi.py 的 lowspeed_metrics，先扣掉拟合的伺服滞后）：
- 一下动作 = 参考同方向连续走的一段（参考速度 ≥ 2°/s、方向不变），行程 ≥ 3°。按这一下的**峰值参考速度**分档：
  30～60（约 40°/s 的动作）、60～100、100 以上；30 以下的单列，不作为目标。
- 停顿占比 = 这一档所有动作里“跟不动”连续 ≥ 0.04 s 的时间 / 动作总时长。
- 中途又停 = 关节已经走出 1° 以后又出现停顿的动作占比（起步晚不算在内）。
- 速度合格 = 参考 ≥ 10°/s 时，实际速度（±15 ms 差分）在参考 0.5～1.5 倍以内的时间占比。没有摩擦的假手臂接近 100%。
- 峰速比 = 这一下里实际最大速度 / 参考峰值速度（中位数）。1.0 = 没有窜。
"""
from __future__ import annotations

import glob
import json
import os
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(ROOT / "win"))
import arm_protocol as proto  # noqa: E402
import analyze_multi as am  # noqa: E402
from analyze_run import load, hw_time  # noqa: E402

DT = 0.005
LOGS = ROOT / "logs" / "arm24"
CLASSES = [(30, 60, "30～60"), (60, 100, "60～100"), (100, 400, "100 以上"), (0, 30, "30 以下")]


def moves_of(csv_path: Path):
    """一条记录里每个关节的每一下动作。"""
    meta, data = load(csv_path)
    segs = [e for e in meta["events"] if e["event"] == "segment"]
    k = next((i for i, e in enumerate(segs) if e["type"] in ("TrajLine", "Timeline")), None)
    if k is None or k + 1 >= len(segs):
        return meta, []
    ts, te = segs[k]["t"], segs[k + 1]["t"]
    tt = np.arange(ts + 0.3, te - 0.1, DT)
    out = []
    for j in proto.joints_for(meta):
        d = data.get(j.reply_id)
        if d is None or len(d["t"]) < 100:
            continue
        base = (meta.get("joints", {}).get(j.name) or {}).get("base_deg") or 0.0
        pos, ref = d["pos"] * j.deg_per_count + base, d["p_ref"] * j.deg_per_count + base
        th = hw_time(d, d["t"])
        A, R = np.interp(tt, th, pos), np.interp(tt, th, ref)
        if np.ptp(R) < 0.5:
            continue
        _, _, det = am.lowspeed_metrics(A, R, DT, detail=True)
        Rs, sg, stall = det["Rs"], det["sg"], det["stall"]
        n = len(A)
        VR = np.zeros(n)
        VR[2:-2] = (Rs[4:] - Rs[:-4]) / (4 * DT)
        aV = np.abs(VR)
        V30 = np.zeros(n)
        V30[3:-3] = (A[6:] - A[:-6]) / (6 * DT)
        act, i = aV >= 2, 0
        while i < n:
            if not act[i]:
                i += 1
                continue
            q = i
            while q < n and act[q] and sg[q] == sg[i]:
                q += 1
            s, trav = sg[i], float((Rs[q - 1] - Rs[i]) * sg[i])
            if trav >= 3.0 and i > 60 and q < n - 60:
                runs = am._runs(stall[i:q], np.arange(q - i) * DT, 0.04 - 1e-9)
                prog = (A[i:q] - A[i]) * s
                k1 = int(np.argmax(prog >= 1.0)) if (prog >= 1.0).any() else q - i
                m10 = aV[i:q] >= 10
                okv = (V30[i:q] * s >= 0.5 * aV[i:q]) & (V30[i:q] * s <= 1.5 * aV[i:q])
                e2 = min(n, q + 20)
                out.append({"joint": j.name, "label": j.label, "t": float(tt[i] - ts), "dir": int(s), "trav": trav,
                            "dur": (q - i) * DT, "vpk": float(aV[i:q].max()), "stall": float(stall[i:q].sum() * DT),
                            "start_delay": sum((min(b, k1) - a) * DT for a, b in runs if a < k1),
                            "n_mid": sum(1 for a, b in runs if a >= k1),
                            "ok_s": float((okv & m10).sum() * DT), "sec10": float(m10.sum() * DT),
                            "vratio": float((V30[i:e2] * s).max() / aV[i:q].max()),
                            "lag_max": float(((R[i:e2] - A[i:e2]) * s).max())})
            i = q
    return meta, out


def cls(v):
    return next(c for a, b, c in CLASSES if a <= v < b)


def cell(L):
    """一格：下数 · 停顿占比 · 中途又停 · 速度合格 · 峰速比。"""
    if len(L) < 3:
        return "—"
    dur, st = sum(m["dur"] for m in L), sum(m["stall"] for m in L)
    s10 = sum(m["sec10"] for m in L)
    return (f"{len(L)} 下 · {100 * st / dur:.0f}% · {100 * np.mean([m['n_mid'] > 0 for m in L]):.0f}% · "
            f"{100 * sum(m['ok_s'] for m in L) / max(s10, 1e-9):.0f}% · {np.median([m['vratio'] for m in L]):.2f}")


def table(groups, labels, out):
    """groups：[(列名, [动作…])]。每个关节 × 每档一行，每列一格。"""
    for a, b, c in CLASSES:
        out.append(f"\n### 峰值参考速度 {c}°/s 的动作\n")
        out.append("| 关节 | " + " | ".join(g for g, _ in groups) + " |")
        out.append("| --- |" + " --- |" * len(groups))
        for lab in labels:
            cells = [cell([m for m in L if m["label"] == lab and cls(m["vpk"]) == c]) for _, L in groups]
            if any(x != "—" for x in cells):
                out.append(f"| {lab} | " + " | ".join(cells) + " |")


def family(sc):
    return ("胸前乱动" if sc.startswith("chest") else "连贯动作" if sc.startswith("flow") else "舞蹈" if sc.startswith("dance")
            else "分步编排")


def main():
    args = sys.argv[1:]
    head = "每格：下数 · 停顿占比 · 中途又停的动作占比 · 速度合格 · 峰速比（定义见 `moves.py` 开头）。\n"
    if args:
        groups = []
        for a in args:
            p = Path(a) if a.endswith(".csv") else LOGS / (f"{a[:-len(Path(a).name)]}run_show_{Path(a).name}.csv" if "/" in a else f"run_show_{a}.csv")
            meta, mv = moves_of(p)
            end = "中止" if meta.get("abort") else "正常结束"
            groups.append((f"{p.stem[9:]}（{end}）", mv))
            print(p.name, os.path.basename(str(meta["args"].get("script"))), end, "set:", meta["args"].get("set") or "—")
        labels = sorted({m["label"] for _, L in groups for m in L})
        out = ["# 按一下动作评分：记录对比\n", head]
        table(groups, labels, out)
        (HERE / "moves_compare.md").write_text("\n".join(out) + "\n", encoding="utf-8")
        print("\n".join(out))
        return
    fam, n_run = {}, {}
    for f in sorted(glob.glob(str(LOGS / "run_show_*.json"))):
        m = json.loads(Path(f).read_text(encoding="utf-8"))
        sc = os.path.basename(str(m["args"].get("script")))
        if m.get("abort") or m.get("cancel") or m["args"].get("fake") or sc.startswith("sweep_") or "_x0." in sc or "slow" in sc:
            continue
        _, mv = moves_of(Path(f).with_suffix(".csv"))
        if mv:
            fam.setdefault(family(sc), []).extend(mv)
            n_run[family(sc)] = n_run.get(family(sc), 0) + 1
    order = [k for k in ("胸前乱动", "连贯动作", "舞蹈", "分步编排") if k in fam]
    groups = [("全部", [m for k in order for m in fam[k]])] + [(f"{k}（{n_run[k]} 条）", fam[k]) for k in order]
    labels = sorted({m["label"] for _, L in groups for m in L})
    out = [f"# 现有原速编排按一下动作评分（{sum(n_run.values())} 条实机记录，2026-11-05～11-18）\n", head]
    table(groups, labels, out)
    (HERE / "moves_baseline.md").write_text("\n".join(out) + "\n", encoding="utf-8")
    print(f"{sum(n_run.values())} 条记录，{sum(len(v) for v in fam.values())} 下 → moves_baseline.md")


if __name__ == "__main__":
    main()
