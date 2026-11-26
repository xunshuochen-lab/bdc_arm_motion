"""    python extract_hops.py [关节名，默认 a2_elbow]     # → fit1_<关节名>.pkl

右手肘：从匀速扫描的实机记录里取出每一次“停着 → 脱开 → 一跳”的片段（1 ms 网格：位置、估算输出、参考）。"""
import sys, json, glob, os, pickle
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "win"))
import arm_protocol as proto  # noqa
from analyze_run import load, hw_time  # noqa

JN = sys.argv[1] if len(sys.argv) > 1 else "a2_elbow"
PRE, POST = 60, 200          # ms
out = []
for f in sorted(glob.glob(str(ROOT / "logs/arm24/run_show_*.json"))):
    m = json.load(open(f, encoding="utf-8"))
    sc = os.path.basename(str(m["args"].get("script")))
    if m["args"].get("fake") or not sc.startswith(("sweep_chest", "sweep_hello")):
        continue
    rid = os.path.basename(f)[9:-5]
    meta, data = load(Path(f).with_suffix(".csv"))
    segs = [e for e in meta["events"] if e["event"] == "segment"]
    k = next((i for i, e in enumerate(segs) if e["type"] == "TrajLine"), None)
    if k is None:
        continue
    ts = segs[k]["t"]
    te = segs[k + 1]["t"] if k + 1 < len(segs) else None
    j = {x.name: x for x in proto.joints_for(meta)}[JN]
    d = data[j.reply_id]
    base = meta["joints"][JN]["base_deg"]
    th = hw_time(d, d["t"]) - ts
    pos, ref = d["pos"] * j.deg_per_count + base, d["p_ref"] * j.deg_per_count + base
    t1 = (te - ts) if te else th[-1]
    g = np.arange(1.0, t1 - 0.5, 0.001)
    P, R, U, UF = np.interp(g, th, pos), np.interp(g, th, ref), np.interp(g, th, d["pwm_est"]), np.interp(g, th, d["pwm_ff"])
    n = len(g)
    VR = np.gradient(R, 0.001)
    i = 60
    cnt = 0
    while i < n - POST - 5:
        w = P[i - 50:i]
        if np.ptp(w) < 0.5:
            ps = float(np.median(w))
            for s in (1, -1):
                # 之后 80 ms 内沿 s 方向走出 ≥ 1°，且第一次越过 0.4° 就在这一毫秒
                if (P[i] - ps) * s > 0.4 and (P[i - 1] - ps) * s <= 0.4 and ((P[i:i + 80] - ps) * s).max() >= 1.0 and VR[i] * s > 3:
                    a, b = i - PRE, i + POST
                    out.append(dict(rid=rid, script=sc, dir=s, t=float(g[i]), ps=ps, P=P[a:b].copy(), R=R[a:b].copy(), U=U[a:b].copy(), UF=UF[a:b].copy(),
                                    vref=float(abs(VR[i])), still_ms=int(next((q for q in range(50, 600) if i - q - 1 < 0 or np.ptp(P[i - q - 1:i - 10]) >= 0.5), 600))))
                    cnt += 1
                    i += 40
                    break
        i += 1
    print(rid, sc, cnt, flush=True)
pickle.dump(out, open(Path(__file__).with_name(f"fit1_{JN}.pkl"), "wb"))
print(len(out), "events")
