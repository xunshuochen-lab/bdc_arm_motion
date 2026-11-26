"""振荡段统计：速度来回换向、相邻反向峰都 > 60°/s、间隔 < 0.15 s，连续 ≥ 4 个峰算一段。用法：bursts.py <rid 或 fake/rid> …"""
import sys, numpy as np
from pathlib import Path
ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "win"))
import arm_protocol as proto
from analyze_run import load, hw_time
def get(rid, jn="a2_elbow"):
    p = ROOT / "logs/arm24" / (f"fake/run_show_{rid[5:]}.csv" if rid.startswith("fake/") else f"run_show_{rid}.csv")
    meta, data = load(p)
    segs = [e for e in meta["events"] if e["event"] == "segment"]; k = next(i for i, e in enumerate(segs) if e["type"] == "TrajLine"); ts = segs[k]["t"]
    j = {x.name: x for x in proto.joints_for(meta)}[jn]; d = data[j.reply_id]; base = meta["joints"][jn]["base_deg"]
    th = hw_time(d, d["t"]) - ts
    g = np.arange(0.5, th[-1] - 0.05, 0.005); f = lambda x: np.interp(g, th, x)
    return meta, g, f(d["pos"] * j.deg_per_count + base), f(d["p_ref"] * j.deg_per_count + base), f(d["speed"] * proto.SPEED_RAW_COUNTS_PER_S * j.deg_per_count)
def bursts(g, pos, ref, spd, thr=60.0):
    ext = []
    for i in range(2, len(spd) - 2):
        if abs(spd[i]) >= thr and all(abs(spd[i]) >= abs(spd[i + k]) for k in (-2, -1, 1, 2)):
            if ext and np.sign(spd[i]) == np.sign(spd[ext[-1]]):
                if abs(spd[i]) > abs(spd[ext[-1]]) and g[i] - g[ext[-1]] < 0.06: ext[-1] = i
                elif g[i] - g[ext[-1]] >= 0.06: ext.append(i)
            else: ext.append(i)
    out, cur = [], []
    for a, b in zip(ext, ext[1:]):
        if np.sign(spd[a]) != np.sign(spd[b]) and g[b] - g[a] < 0.15:
            if not cur: cur = [a]
            cur.append(b)
        else:
            if len(cur) >= 4: out.append(cur)
            cur = []
    if len(cur) >= 4: out.append(cur)
    VR = np.gradient(ref, 0.005)
    return [dict(t0=g[c[0]], dur=g[c[-1]] - g[c[0]], hz=(len(c) - 1) / 2 / (g[c[-1]] - g[c[0]]), pk=float(np.abs(spd[c[0]:c[-1] + 1]).max()), swing=float(np.ptp(pos[c[0]:c[-1] + 1])),
                 ref=float(np.median(ref[c[0]:c[-1] + 1])), vpre=float(np.median(VR[max(0, c[0] - 60):c[0]]))) for c in out]
if __name__ == "__main__":
    for rid in sys.argv[1:]:
        meta, g, pos, ref, spd = get(rid)
        B = bursts(g, pos, ref, spd)
        print(f"{rid}: {len(B)} 处" + ("：" + "；".join(f"{b['t0']:.1f}s {b['hz']:.0f}Hz 摆幅{b['swing']:.1f}° 峰速{b['pk']:.0f}（之前参考 {b['vpre']:+.0f}°/s，在 {b['ref']:.0f}°）" for b in B[:8]) if B else ""), "| 结束：", meta.get("abort") or "正常")
