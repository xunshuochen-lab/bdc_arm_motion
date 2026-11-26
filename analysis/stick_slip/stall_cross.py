"""参考每次往上 / 往下经过某个角度：有没有在那附近停（实际角度在 ±1.5° 内停顿 ≥40 ms），和经过时的参考速度、其它关节角度的关系。
用法：stall_cross.py <关节> <角度,角度> <rid,…>"""
import sys, numpy as np
from pathlib import Path
ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "win"))
import arm_protocol as proto, analyze_multi as am
from analyze_run import load, hw_time
JN = sys.argv[1]; ARM = JN[:3]
ANG = [float(x) for x in sys.argv[2].split(",")]
DT = 0.005
rows = []
for r in sys.argv[3].split(","):
    meta, data = load(ROOT / "logs/arm24" / f"run_show_{r}.csv")
    segs = [e for e in meta["events"] if e["event"] == "segment"]
    k = next(i for i, e in enumerate(segs) if e["type"] == "TrajLine"); ts, te = segs[k]["t"], segs[k + 1]["t"]
    J = {x.name: x for x in proto.joints_for(meta)}
    j = J[JN]; d = data[j.reply_id]; base = meta["joints"][JN]["base_deg"]
    tt = np.arange(ts + 0.6, te - 0.2, DT); th = hw_time(d, d["t"])
    A, R = np.interp(tt, th, d["pos"] * j.deg_per_count + base), np.interp(tt, th, d["p_ref"] * j.deg_per_count + base)
    oth = {}
    for nm in ("shoulder_pitch", "shoulder_roll", "upper_arm", "forearm"):
        jj = J[ARM + nm]; dd = data[jj.reply_id]
        oth[nm] = np.interp(tt, hw_time(dd, dd["t"]), dd["pos"] * jj.deg_per_count + meta["joints"][ARM + nm]["base_deg"])
    _, _, det = am.lowspeed_metrics(A, R, DT, detail=True)
    Rs, stall = det["Rs"], det["stall"]
    VR = np.gradient(Rs, DT)
    for c in ANG:
        for s in (1, -1):
            x = Rs - c
            for i in np.where((x[1:] * s > 0) & (x[:-1] * s <= 0))[0]:
                # 参考过这个角度前后 0.5 s 内，实际角度在 c±1.5° 时的停顿时间
                a, b = max(0, i - 40), min(len(A), i + 120)
                m = stall[a:b] & (np.abs(A[a:b] - c) <= 1.5) & (VR[a:b] * s > 2)
                st = m.sum() * DT
                # 参考是从多远的地方过来的（这一下动作从哪里起步）
                q = i
                while q > 0 and VR[q] * s > 2: q -= 1
                rows.append(dict(c=c, s=s, stall=st, vref=abs(VR[i]), start_dist=abs(Rs[i] - Rs[q]), t=tt[i] - ts, rid=r, **{k2: float(v[i]) for k2, v in oth.items()}))
for c in ANG:
    for s, nm in ((1, "往上"), (-1, "往下")):
        S = [x for x in rows if x["c"] == c and x["s"] == s]
        if len(S) < 8: continue
        Y = [x for x in S if x["stall"] >= 0.04]; N = [x for x in S if x["stall"] < 0.04]
        print(f"\n== {JN} {nm}过 {c:.0f}°：{len(S)} 次，停了的 {len(Y)} 次（{100*len(Y)/len(S):.0f}%），停的那些中位停 {1000*np.median([x['stall'] for x in Y]) if Y else 0:.0f} ms")
        for k2, lab in (("vref", "经过时参考速度 °/s"), ("start_dist", "这一下从多远起步 °"), ("forearm", "小臂角 °"), ("upper_arm", "大臂角 °"), ("shoulder_roll", "肩滚转 °"), ("shoulder_pitch", "肩俯仰 °")):
            f = lambda L: "—" if not L else "%.0f (%.0f～%.0f)" % tuple(np.percentile([x[k2] for x in L], [50, 10, 90]))
            print(f"   {lab}: 停了的 {f(Y)} ｜ 没停的 {f(N)}")
        # 按参考速度分档的停顿比例
        for lo, hi in ((0, 20), (20, 40), (40, 60), (60, 200)):
            B = [x for x in S if lo <= x["vref"] < hi]
            if B: print(f"   参考速度 {lo}～{hi}: {len(B)} 次，停 {100*np.mean([x['stall'] >= 0.04 for x in B]):.0f}%")
        for lo, hi in ((0, 2), (2, 6), (6, 15), (15, 200)):
            B = [x for x in S if lo <= x["start_dist"] < hi]
            if B: print(f"   起步点离这里 {lo}～{hi}°: {len(B)} 次，停 {100*np.mean([x['stall'] >= 0.04 for x in B]):.0f}%")
