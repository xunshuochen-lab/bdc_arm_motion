"""肘在哪些角度停：按实际角度 2° 一格，统计参考往上 / 往下经过这一格的次数、停在这一格的总时间、每次经过平均停多久。
用法：stall_map.py <关节> <组名=rid,rid> …"""
import sys, numpy as np
from pathlib import Path
ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "win"))
import arm_protocol as proto, analyze_multi as am
from analyze_run import load, hw_time
JN = sys.argv[1]
DT = 0.005
EDGES = np.arange(8, 112, 2.0)
for arg in sys.argv[2:]:
    name, rids = arg.split("=")
    st = {1: np.zeros(len(EDGES) - 1), -1: np.zeros(len(EDGES) - 1)}
    cr = {1: np.zeros(len(EDGES) - 1), -1: np.zeros(len(EDGES) - 1)}
    nst = {1: np.zeros(len(EDGES) - 1), -1: np.zeros(len(EDGES) - 1)}
    for r in rids.split(","):
        meta, data = load(ROOT / "logs/arm24" / f"run_show_{r}.csv")
        segs = [e for e in meta["events"] if e["event"] == "segment"]
        k = next(i for i, e in enumerate(segs) if e["type"] == "TrajLine"); ts, te = segs[k]["t"], segs[k + 1]["t"]
        j = {x.name: x for x in proto.joints_for(meta)}[JN]; d = data[j.reply_id]; base = meta["joints"][JN]["base_deg"]
        tt = np.arange(ts + 0.6, te - 0.2, DT); th = hw_time(d, d["t"])
        A, R = np.interp(tt, th, d["pos"] * j.deg_per_count + base), np.interp(tt, th, d["p_ref"] * j.deg_per_count + base)
        _, _, det = am.lowspeed_metrics(A, R, DT, detail=True)
        Rs, sg, stall = det["Rs"], det["sg"], det["stall"]
        VR = np.gradient(Rs, DT)
        for s in (1, -1):
            mv = (VR * s > 5)
            b = np.digitize(A, EDGES) - 1
            ok = (b >= 0) & (b < len(EDGES) - 1)
            m = mv & stall & ok
            np.add.at(st[s], b[m], DT)
            # 停顿的次数（开始的那一格）
            run = m.astype(int); starts = np.where((run[1:] == 1) & (run[:-1] == 0))[0] + 1
            # 只算 ≥ 40 ms 的
            for i0 in starts:
                i1 = i0
                while i1 < len(run) and run[i1]: i1 += 1
                if (i1 - i0) * DT >= 0.04: nst[s][b[i0]] += 1
            # 参考经过每格中心的次数
            for q, c in enumerate((EDGES[:-1] + EDGES[1:]) / 2):
                x = Rs - c
                cr[s][q] += np.sum((x[1:] * s > 0) & (x[:-1] * s <= 0))
    print(f"\n===== {name}（{JN}）")
    for s, nm in ((1, "往上"), (-1, "往下")):
        tot = st[s].sum()
        print(f"-- {nm}：停顿总时间 {tot:.1f} s。角度格（°）: 参考经过次数 / 停顿次数 / 停顿时间 s / 每次经过停 ms")
        line = []
        for q in range(len(EDGES) - 1):
            if cr[s][q] >= 4:
                line.append((EDGES[q], cr[s][q], nst[s][q], st[s][q], 1000 * st[s][q] / cr[s][q]))
        for e0, c, n, t, per in line:
            bar = "#" * int(round(per / 10))
            print(f"   {e0:5.0f}～{e0+2:<4.0f} {c:4.0f} / {n:3.0f} / {t:5.2f} / {per:5.0f}  {bar}")
