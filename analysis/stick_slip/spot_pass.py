"""卡点多推（spots）的评分：参考每次经过某个角度时，关节在那附近停没停、经过时窜没窜。

    python spot_pass.py a2_elbow 79.2,89.3 "默认=记录编号,记录编号" "小=…" "大=…"     # 记录编号前写 fake/ 是假手臂 / 模型的记录

每个角度、每个方向一行：经过次数 · 停住的比例（实际角度在 ±1.5° 内停顿 ≥ 40 ms）· 停的那些中位停多久 ·
经过时比参考快出多少（实际角度在 角度 −2.5°～+3.5°（沿运动方向）这一段里，实际速度 − 参考速度 的最大值，取各次的中位 / 最大）·
冲过参考多少度（同一段里的最大值，取各次的中位 / 最大）。再按参考速度分档列停住的比例。
"""
import sys, numpy as np
from pathlib import Path
ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "win"))
import arm_protocol as proto, analyze_multi as am
from analyze_run import load, hw_time
JN = sys.argv[1]
ANG = [float(x) for x in sys.argv[2].split(",")]
DT = 0.005
P = lambda r: ROOT / "logs/arm24" / (f"fake/run_show_{r[5:]}.csv" if r.startswith("fake/") else f"run_show_{r}.csv")
res = {}
for arg in sys.argv[3:]:
    name, rids = arg.split("=")
    rows = []
    for r in rids.split(","):
        meta, data = load(P(r))
        segs = [e for e in meta["events"] if e["event"] == "segment"]
        k = next(i for i, e in enumerate(segs) if e["type"] == "TrajLine"); ts, te = segs[k]["t"], segs[k + 1]["t"]
        j = {x.name: x for x in proto.joints_for(meta)}[JN]; d = data[j.reply_id]; base = meta["joints"][JN]["base_deg"]
        tt = np.arange(ts + 0.6, te - 0.2, DT); th = hw_time(d, d["t"])
        A, R = np.interp(tt, th, d["pos"] * j.deg_per_count + base), np.interp(tt, th, d["p_ref"] * j.deg_per_count + base)
        _, _, det = am.lowspeed_metrics(A, R, DT, detail=True)
        Rs, stall = det["Rs"], det["stall"]
        VR = np.gradient(Rs, DT)
        n = len(A)
        V30 = np.zeros(n); V30[3:-3] = (A[6:] - A[:-6]) / (6 * DT)
        for c in ANG:
            for s in (1, -1):
                x = Rs - c
                for i in np.where((x[1:] * s > 0) & (x[:-1] * s <= 0))[0]:
                    a, b = max(0, i - 60), min(n, i + 140)
                    m = stall[a:b] & (np.abs(A[a:b] - c) <= 1.5) & (VR[a:b] * s > 2)
                    zone = ((A[a:b] - c) * s >= -2.5) & ((A[a:b] - c) * s <= 3.5)
                    over = float(((V30[a:b] - VR[a:b]) * s)[zone].max()) if zone.any() else np.nan
                    lead = float(((A[a:b] - R[a:b]) * s)[zone].max()) if zone.any() else np.nan
                    rows.append(dict(c=c, s=s, stall=m.sum() * DT, vref=abs(VR[i]), over=over, lead=lead))
    res[name] = rows
print(JN, "｜每格：经过次数 · 停住的比例 · 停的那些中位 ms ｜ 比参考快出 °/s 中位 / 最大 ｜ 冲过参考 ° 中位 / 最大")
for c in ANG:
    for s, nm in ((1, "往上"), (-1, "往下")):
        print(f"\n== {nm}过 {c:g}°")
        for name, rows in res.items():
            S = [x for x in rows if x["c"] == c and x["s"] == s]
            if not S:
                continue
            Y = [x for x in S if x["stall"] >= 0.04]
            ov = [x["over"] for x in S if x["over"] == x["over"]]; ld = [x["lead"] for x in S if x["lead"] == x["lead"]]
            by = " ".join(f"{lo}～{hi}:{100 * np.mean([x['stall'] >= 0.04 for x in B]):.0f}%({len(B)})" for lo, hi in ((0, 25), (25, 35), (35, 50), (50, 200))
                          for B in [[x for x in S if lo <= x["vref"] < hi]] if B)
            print(f"   {name}: {len(S)} 次 · {100 * len(Y) / len(S):.0f}% · {1000 * np.median([x['stall'] for x in Y]) if Y else 0:.0f} ms ｜ {np.median(ov):+.0f} / {np.max(ov):+.0f} ｜ {np.median(ld):+.1f} / {np.max(ld):+.1f} ｜ 按参考速度 {by}")
