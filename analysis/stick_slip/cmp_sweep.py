"""匀速扫描：模型记录和真机记录的分段评分并排（右手肘）。用法：cmp_sweep.py <真机 rid,...> <模型 rid,...>"""
import sys, numpy as np
from pathlib import Path
ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "win"))
import arm_protocol as proto, analyze_multi as am
from analyze_run import load, hw_time
def rows(path, jn="a2_elbow"):
    meta, data = load(path)
    segs = [e for e in meta["events"] if e["event"] == "segment"]
    k = next(i for i, e in enumerate(segs) if e["type"] == "TrajLine"); ts, te = segs[k]["t"], segs[k + 1]["t"]
    j = {x.name: x for x in proto.joints_for(meta)}[jn]; d = data[j.reply_id]
    base = meta["joints"][jn]["base_deg"]
    tt = np.arange(ts + 0.6, te - 0.2, 0.005)
    th = hw_time(d, d["t"])
    A, R = np.interp(tt, th, d["pos"] * j.deg_per_count + base), np.interp(tt, th, d["p_ref"] * j.deg_per_count + base)
    out = {}
    for mk in am.load_marks(meta):
        if not mk["name"].startswith(("上行", "下行")): continue
        sel = np.zeros(len(tt), bool)
        for a0, a1 in mk["spans"]: sel |= (tt - ts >= a0) & (tt - ts < a1)
        _, mr = am.lowspeed_metrics(A, R, 0.005, sel=sel)
        best = max((r for r in mr if r["cat"] == "全部"), key=lambda r: r["sec"])
        out[mk["name"]] = best
    return out
def avg(paths):
    R = [rows(p) for p in paths]
    keys = R[0].keys()
    return {k: {f: float(np.nanmean([r[k][f] for r in R])) for f in ("frac", "stall_med", "longest", "stalls_per_s", "hop_med", "over100_med", "err_p95_sent", "v_ripple", "v_ok")} for k in keys}
def P(r): return ROOT / "logs/arm24" / (f"fake/run_show_{r[5:]}.csv" if r.startswith("fake/") else f"run_show_{r}.csv")
real = avg([P(r) for r in sys.argv[1].split(",")]); sim = avg([P(r) for r in sys.argv[2].split(",")])
print("每格：真机 → 模型")
print("| 段 | 跟不动占比 | 停顿中位 ms | 最长停 s | 每秒停 | 一跳 ° | 脱开后多走 ° | 误差95% ° | 速度波动 | 速度合格 |")
print("| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |")
for k in real:
    a, b = real[k], sim[k]
    print(f"| {k} | {a['frac']*100:.0f}% → {b['frac']*100:.0f}% | {a['stall_med']*1000:.0f} → {b['stall_med']*1000:.0f} | {a['longest']:.2f} → {b['longest']:.2f} | {a['stalls_per_s']:.1f} → {b['stalls_per_s']:.1f} | {a['hop_med']:.1f} → {b['hop_med']:.1f} | {a['over100_med']:.1f} → {b['over100_med']:.1f} | {a['err_p95_sent']:.1f} → {b['err_p95_sent']:.1f} | {a['v_ripple']*100:.0f}% → {b['v_ripple']*100:.0f}% | {a['v_ok']*100:.0f}% → {b['v_ok']*100:.0f}% |")
