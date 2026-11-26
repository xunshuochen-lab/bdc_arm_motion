"""离线分析（只读实机记录，不改程序和参数）：右手肘（第二只 0x403）的起步事件表 + 判卡判据回放。

    python a2_elbow_events.py              # → a2_elbow_events.csv（全部事件）、a2_elbow_events.md（报告）

用 11-06、11-07 所有连续轨迹的实机记录（胸前乱动、仿真编排 flow_*、跳舞；含中止的）。

事件 = 参考在走（≥ 5°/s）、关节停在原地、而且落后在运动方向上：
- 跟随比同 lowspeed_baseline.py（窗内参考约走 1.5°，实际沿指令方向走的不到三成），连续 ≥ 0.08 s；
- 停住位置 = 这段的中位角度；往前找到关节进入停住位置 ±0.6° 的时刻（停下）；
- **开始落后** = 停下之后参考领先实际超过 0.3° 的时刻（上一跳冲过头、参考还没追上来的那段不算）；
- **开始持续移动** = 关节沿指令方向离开停住位置 0.6°、并在 0.3 s 内走出 ≥ 2° 的时刻；参考先掉头或记录结束就算“没脱开”；
- 停了多久 = 开始持续移动 − 开始落后。只留 ≥ 0.06 s、落后 ≥ 1° 的。同一次停顿只算一个事件（时间段重叠、方向相同的合并）。

PWM 都是记录里按固件参数复原的**闭环总输出估算值**（前馈 + 位置环 + 速度环 + 积分），只能当同一台架上的相对量看；
“起步前”和“动起来后”的差不是一个可以直接加进补偿的量。

判据回放（按记录里每一帧回包，和 arm_test.py 里用的量一样：60 ms 最小二乘速度、60 ms 位置峰峰）：
- 旧判据（原地不动）：方向已定、落后 > 0.3°、速度 < 8°/s、峰峰 < 0.8°，连续 40 ms。
  方向：参考 ≥ 30°/s 按参考方向；慢于 30°/s 要落后 > 2.5° 才按落后方向。
- 新判据（11-06 17:36 起）：旧判据，或者 参考 ≥ 5°/s、落后在运动方向上 > 3°、速度 < 参考的一半，连续 40 ms。
- 位移判据（还没实现，只是回放看能早多少）：往回看一个窗（参考走 1.5° 的时间，0.06～0.30 s），窗内参考沿运动方向走了 ≥ 1°、
  实际走的不到它的三成、而且落后 > 0.5°。不加延时（窗本身就是延时）。
回放只对“第一次触发之前”成立：触发之后推力变了，关节怎么动也跟着变。
"""
from __future__ import annotations

import csv
import glob
import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(ROOT / "win"))
import arm_protocol as proto  # noqa: E402
import show_merge as sm  # noqa: E402
import show_random as sr  # noqa: E402
from analyze_run import load, hw_time  # noqa: E402

LOGS = ROOT / "logs" / "arm24"
DT = 0.005
JN = "a2_elbow"
STICK_WINDOW, STICK_VEL, STICK_MIN_VREF, HOLD_ASSIST = 0.06, 8.0, 30.0, 2.5      # 右肘 host_ff.json
STICK_LAG, STILL_PP, ON_DELAY, RESCUE_VMIN, RESCUE_LAG = 0.3, 0.8, 0.040, 5.0, 3.0  # arm_test.py 常数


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


def era(rid):
    """这次记录跑的时候，连续轨迹里的卡住救援是哪一版。"""
    if rid < "20261106_1440":
        return "没有救援"
    if rid < "20261106_1736":
        return "原地不动判据"
    return "加了按落后判据"


def replay(th, pos, ref, v, k0, k1):
    """从第 k0 帧到 k1 帧逐帧回放三种判据，返回各自第一次触发的帧号（没有就 None）。"""
    first = {"old": None, "new": None, "disp": None}
    since = {"old": None, "new": None}
    for k in range(k0, k1 + 1):
        # 60 ms 最小二乘速度、峰峰（同 speed_dps / spread_deg：往回取到 ≥ 窗长的那一帧为止）
        q = k
        while q > 0 and th[k] - th[q] < STICK_WINDOW:
            q -= 1
        tt, pp_ = th[q:k + 1] - th[k], pos[q:k + 1]
        if len(tt) < 2:
            continue
        den = np.sum((tt - tt.mean()) ** 2)
        v_st = float(np.sum((tt - tt.mean()) * (pp_ - pp_.mean())) / den) if den > 0 else 0.0
        pp = float(np.ptp(pp_))
        lag = ref[k] - pos[k]
        if abs(v[k]) >= STICK_MIN_VREF:
            sdir = 1 if v[k] > 0 else -1
        elif abs(lag) > HOLD_ASSIST:
            sdir = 1 if lag > 0 else -1
        else:
            sdir = 0
        old = sdir != 0 and lag * sdir > STICK_LAG and abs(v_st) < STICK_VEL and pp < STILL_PP
        new = old or (abs(v[k]) >= RESCUE_VMIN and sdir * v[k] > 0 and lag * sdir > RESCUE_LAG and v_st * sdir < 0.5 * abs(v[k]))
        for name, cond in (("old", old), ("new", new)):
            if cond:
                since[name] = since[name] if since[name] is not None else th[k]
                if first[name] is None and th[k] - since[name] >= ON_DELAY:
                    first[name] = k
            else:
                since[name] = None
        if first["disp"] is None and abs(v[k]) >= RESCUE_VMIN:
            s = 1 if v[k] > 0 else -1
            w = min(0.30, max(0.06, 1.5 / abs(v[k])))
            q2 = k
            while q2 > 0 and th[k] - th[q2] < w:
                q2 -= 1
            d_ref, d_act = (ref[k] - ref[q2]) * s, (pos[k] - pos[q2]) * s
            if d_ref >= 1.0 and d_act < 0.3 * d_ref and lag * s > 0.5:
                first["disp"] = k
    return first


def analyze(csv_path, phys, read):
    meta, data = load(csv_path)
    rid = csv_path.stem.replace("run_show_", "")
    js = {j.name: j for j in proto.joints_for(meta)}
    if JN not in js:
        return [], None
    segs = [e for e in meta["events"] if e["event"] == "segment"]
    k = next((i for i, e in enumerate(segs) if e["type"] == "TrajLine"), None)
    if k is None:
        return [], None
    ts = segs[k]["t"]
    j = js[JN]
    d = data[j.reply_id]
    base = (meta["joints"].get(JN) or {}).get("base_deg") or 0.0
    th = hw_time(d, d["t"])
    te = segs[k + 1]["t"] if k + 1 < len(segs) else th[-1]
    ab = next((e["t"] for e in meta["events"] if e["event"] == "abort_hold"), None)
    if ab is not None:
        te = min(te, ab - 0.3)          # 中止前 0.3 s 开始参考已经被拉回关节位置
    pos_r, ref_r = d["pos"] * j.deg_per_count + base, d["p_ref"] * j.deg_per_count + base
    v_r = d["v_ff"] * proto.SPEED_RAW_COUNTS_PER_S * j.deg_per_count
    tt = np.arange(ts + 0.3, te, DT)
    if len(tt) < 200:
        return [], None
    A, R = np.interp(tt, th, pos_r), np.interp(tt, th, ref_r)
    P, F, I = np.interp(tt, th, d["pwm_est"]), np.interp(tt, th, d["pwm_ff"]), np.interp(tt, th, d["integ"])
    n = len(tt)
    VR = np.zeros(n)
    VR[2:-2] = (R[4:] - R[:-4]) / (4 * DT)
    aV, sg = np.abs(VR), np.sign(VR)
    V30 = np.zeros(n)
    V30[3:-3] = (A[6:] - A[:-6]) / (6 * DT)
    h = np.clip(np.round(np.clip(0.75 / np.maximum(aV, 1e-6), 0.03, 0.15) / DT).astype(int), 6, 30)
    idx = np.arange(n)
    lo, hi = np.clip(idx - h, 0, n - 1), np.clip(idx + h, 0, n - 1)
    dA, dR = A[hi] - A[lo], R[hi] - R[lo]
    valid = dR * sg >= 0.3
    ratio = np.where(valid, dA * sg / np.where(valid, np.abs(dR), 1.0), np.nan)
    stall = (aV >= 5) & valid & (ratio < 0.3)

    def other(name, phys_pitch=False):
        jj = js.get(name)
        if jj is None or jj.reply_id not in data:
            return np.zeros(n)
        dd = data[jj.reply_id]
        bb = (meta["joints"].get(name) or {}).get("base_deg") or 0.0
        y = np.interp(tt, hw_time(dd, dd["t"]), dd["pos"] * jj.deg_per_count + bb)
        return np.interp(y, read, phys) if phys_pitch else y
    roll, pitch, ua = other("a2_shoulder_roll"), other("a2_shoulder_pitch", True), other("a2_upper_arm")
    ff = (meta.get("ff") or {}).get(JN, {})
    script = Path(meta["args"].get("script") or "").stem.replace("_traj_map", "")
    events = []
    last = None                                          # 上一个事件的（开始落后, 结束, 方向）
    for a, b in runs_of(stall):
        if (b - a) * DT < 0.08:
            continue
        s = sg[a]
        ps = float(np.median(A[a:b]))
        i0 = a                                           # 停下：往前找进入 ±0.6° 的时刻
        while i0 > 0 and abs(A[i0 - 1] - ps) <= 0.6 and a - i0 < int(1.5 / DT):
            i0 -= 1
        # 开始持续移动
        i_go, q = None, a
        while q < n - 1:
            if VR[q] * s < 2 and q > b:                  # 参考掉头 / 停下
                break
            if (A[q] - ps) * s > 0.6:
                e2 = min(n - 1, q + int(0.3 / DT))
                if ((A[q:e2 + 1] - ps) * s).max() >= 2.0:
                    i_go = q
                    break
            q += 1
        i_end = i_go if i_go is not None else q
        lag_arr = (R[i0:i_end + 1] - A[i0:i_end + 1]) * s
        behind = np.where(lag_arr > 0.3)[0]
        if not len(behind):
            continue
        i_need = i0 + int(behind[0])
        dur = (i_end - i_need) * DT
        lag_max = float(lag_arr.max())
        if dur < 0.06 or lag_max < 1.0:
            continue
        if last is not None and s == last[2] and i_need <= last[1]:   # 和上一个事件是同一次停顿（中间只是跟随比短暂回到 0.3 以上）
            continue
        last = (i_need, i_end, s)
        k0, k1 = int(np.searchsorted(th, tt[i_need] - 0.02)), int(np.searchsorted(th, tt[i_end]))
        fr = replay(th, pos_r, ref_r, v_r, max(1, k0), min(len(th) - 1, k1))
        rel = lambda kk: (th[kk] - tt[i_need]) if kk is not None else np.nan   # noqa: E731
        ev = {"run": rid, "script": script, "era": era(rid), "traj_stiction": "/".join(f"{x:g}" for x in ff.get("traj_stiction", [0, 0])),
              "brake": ff.get("overspeed_brake", 0) or 0,
              "t": tt[i_need] - ts, "ang": ps, "dir": "抬" if s > 0 else "放", "vref_need": float(aV[i_need]),
              "vref_go": float(aV[i_end]), "dur": dur, "lag_max": lag_max, "broke": i_go is not None,
              "roll": float(roll[i_end]), "pitch": float(pitch[i_end]), "ua": float(ua[i_end]),
              "K": float(sr.elbow_load4(roll[i_end], pitch[i_end], A[i_end], ua[i_end])),
              "pwm_need": float(P[max(0, i_need - 2):i_need + 3].mean()), "pwm_go": float(P[max(0, i_end - 6):i_end + 1].mean()),
              "pwm_max": float(P[i_need:i_end + 1].max() if s > 0 else P[i_need:i_end + 1].min()),
              "ff_go": float(F[max(0, i_end - 6):i_end + 1].mean()), "integ_go": float(I[max(0, i_end - 6):i_end + 1].mean()),
              "pwm_after": np.nan, "v_peak": np.nan, "v_mean": np.nan, "hop": np.nan, "vref_after": np.nan,
              "fire_old": rel(fr["old"]), "fire_new": rel(fr["new"]), "fire_disp": rel(fr["disp"])}
        if i_go is not None:
            e2 = min(n - 4, i_go + int(0.2 / DT))
            va = V30[i_go:e2] * s
            ev["v_peak"] = float(va.max())
            ev["v_mean"] = float((A[min(n - 1, i_go + 20)] - A[i_go]) * s / 0.1)
            ev["vref_after"] = float(aV[i_go:min(n, i_go + 20)].mean())
            ev["pwm_after"] = float(P[min(n - 1, i_go + 8):min(n, i_go + 29)].mean())
            q, passed = i_go, False
            while q < e2:
                if V30[q] * s > aV[q]:
                    passed = True
                elif passed:
                    break
                q += 1
            ev["hop"] = float((A[q] - A[i_go]) * s)
        events.append(ev)
    # 经过时间（每 4° 一档、分方向）：参考在走 ≥ 5°/s
    expo = {}
    mv = aV >= 5
    for i in np.where(mv)[0]:
        key = (int(A[i] // 4) * 4, "抬" if sg[i] > 0 else "放")
        expo[key] = expo.get(key, 0.0) + DT
    return events, expo


def main():
    phys, read, _, _ = sm.a2_pitch_tables()
    phys, read = np.array(phys), np.array(read)
    events, expo = [], {}
    nrun = 0
    for jf in sorted(glob.glob(str(LOGS / "run_show_2026110[67]_*.json"))):
        meta = json.loads(Path(jf).read_text(encoding="utf-8"))
        if not any(e.get("type") == "TrajLine" for e in meta["events"] if e["event"] == "segment"):
            continue
        ev, ex = analyze(Path(jf).with_suffix(".csv"), phys, read)
        if ex is None:
            continue
        nrun += 1
        events += ev
        for k, v in ex.items():
            expo[k] = expo.get(k, 0.0) + v
        print(Path(jf).stem, len(ev), flush=True)
    keys = list(events[0])
    with open(HERE / "a2_elbow_events.csv", "w", newline="", encoding="utf-8-sig") as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        w.writerows(events)

    def tm(rid):
        return f"{rid[4:6]}-{rid[6:8]} {rid[9:11]}:{rid[11:13]}"

    def ms(x):
        return f"{x * 1000:+.0f}" if x == x else "没触发"

    def row(e):
        after = (f"{e['pwm_after']:.0f}" if e["pwm_after"] == e["pwm_after"] else "—")
        mv = (f"{e['v_peak']:.0f} / {e['v_mean']:.0f}（参考 {e['vref_after']:.0f}）· 跳 {e['hop']:.1f}°" if e["broke"] else "没脱开")
        return (f"| {tm(e['run'])} {e['script']} | {e['t']:.1f} | {e['ang']:.1f}° {e['dir']} | {e['vref_need']:.0f}→{e['vref_go']:.0f} | "
                f"{e['roll']:.0f} / {e['pitch']:.0f} / {e['ua']:.0f}（{e['K']:.2f}） | {e['dur']:.2f} s · {e['lag_max']:.1f}° | "
                f"{e['pwm_need']:.0f} → {e['pwm_go']:.0f}（前馈 {e['ff_go']:.0f}，积分 {e['integ_go']:.0f}） | {after} | {mv} | "
                f"{ms(e['fire_old'])} / {ms(e['fire_new'])} / {ms(e['fire_disp'])} | {e['era']}，{e['traj_stiction']} |")

    head = ["| 记录 | 轨迹时间 s | 停住位置、方向 | 参考速度 °/s（开始落后→脱开时） | 肩滚转 / 肩俯仰 / 大臂 °（负载系数≈） | 停了多久 · 最大落后 | 估算 PWM：开始落后 → 脱开前 | 动起来后 PWM | 动起来后：峰速 / 前 0.1 s 平均 °/s · 一跳 | 判据触发（相对开始落后，ms）旧 / 新 / 位移 | 当时的救援、起步力 |",
            "| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |"]
    L = ["# 右手肘（第二只）起步事件表（离线）", "",
         f"只读记录算出来的，程序和参数没有动。{nrun} 次连续轨迹实机记录（11-06、11-07，含中止的），共 {len(events)} 个事件。全部在 `a2_elbow_events.csv`，定义见 `a2_elbow_events.py` 开头。", "",
         "- **事件**：参考在走（≥ 5°/s）、肘停在原地、落后在运动方向上；停了多久 = 从参考领先 0.3° 到肘开始持续移动。只留 ≥ 0.06 s、落后 ≥ 1° 的。",
         "- **PWM 是按固件参数复原的闭环总输出估算值**（前馈 + 位置环 + 速度环 + 积分），只能当同一台架上的相对量。“脱开前”和“动起来后”的差**不能**直接加进补偿：脱开前的值里已经有落后攒出来的位置项、积分和起步力。",
         "- 负载系数借用左手肘的公式（约 sin(肩滚转 + 肘)·cos(肩俯仰)），只是近似。肩俯仰已换成真实角度。",
         "- 判据回放三列：旧（原地不动）/ 新（11-06 17:36 起，加了落后 > 3° 且速度 < 参考一半）/ 位移（还没实现）。数字是相对“开始落后”的毫秒数；只对第一次触发之前成立。", ""]
    # A：57° 附近
    A_ = [e for e in events if 53 <= e["ang"] <= 64]
    L += ["## 1. 57° 附近（53～64°）", ""] + head + [row(e) for e in sorted(A_, key=lambda e: (e["run"], e["t"]))] + [""]
    # B：80～95° 典型（每个方向按停得久排，取前 14）
    B_ = [e for e in events if 76 <= e["ang"] <= 100]
    for dname in ("抬", "放"):
        bb = sorted([e for e in B_ if e["dir"] == dname], key=lambda e: -e["dur"])[:14]
        L += [f"## 2. 76～100°，往{'上' if dname == '抬' else '下'}（停得最久的 {len(bb)} 个；共 {sum(1 for e in B_ if e['dir'] == dname)} 个）", ""] + head + [row(e) for e in bb] + [""]
    # C：17:27 91° 那次 + 后面三次同一时刻
    L += ["## 3. 偏快版 19.5～20.3 s 往 105° 抬那一下：17:27 和后面三次", "",
          "同一份编排同一时刻。17:27 用的是原地不动判据，后面三次程序里已经加了按落后判据。", ""] + head
    for rid in ("20261106_172738", "20261106_174819", "20261107_171949", "20261107_172035"):
        ee = [e for e in events if e["run"] == rid and 19.3 <= e["t"] <= 20.4 and e["dir"] == "抬"]
        L += [row(e) for e in ee] if ee else [f"| {tm(rid)} | 19.5～20.3 | 这一下没有达到事件门限（停 < 0.06 s 或落后 < 1°） | | | | | | | | {era(rid)} |"]
    L.append("")
    # D：判据回放汇总
    L += ["## 4. 判据回放汇总（所有事件）", "",
          "相对“开始落后”多久触发（中位 / 90%），以及整段卡住期间一直没触发的比例。", "",
          "| 事件 | 个数 | 旧判据 | 新判据 | 位移判据 | 停了多久 中位 / 90% |", "| --- | --- | --- | --- | --- | --- |"]

    def summ(ee, key):
        x = np.array([e[key] for e in ee])
        ok = x[x == x]
        if not len(x):
            return "—"
        return (f"{np.median(ok) * 1000:.0f} / {np.percentile(ok, 90) * 1000:.0f} ms，" if len(ok) else "") + f"没触发 {100 * (1 - len(ok) / len(x)):.0f}%"

    groups = [("全部", events), ("往上，参考 < 30°/s 时开始落后", [e for e in events if e["dir"] == "抬" and e["vref_need"] < 30]),
              ("往上，参考 ≥ 30°/s", [e for e in events if e["dir"] == "抬" and e["vref_need"] >= 30]),
              ("往下，参考 < 30°/s", [e for e in events if e["dir"] == "放" and e["vref_need"] < 30]),
              ("往下，参考 ≥ 30°/s", [e for e in events if e["dir"] == "放" and e["vref_need"] >= 30])]
    for nm, ee in groups:
        if ee:
            du = np.array([e["dur"] for e in ee])
            L.append(f"| {nm} | {len(ee)} | {summ(ee, 'fire_old')} | {summ(ee, 'fire_new')} | {summ(ee, 'fire_disp')} | {np.median(du):.2f} / {np.percentile(du, 90):.2f} s |")
    L.append("")
    # E：按角度、方向的事件率
    L += ["## 5. 按角度和方向：经过时间、事件数、每秒经过时间的事件数", "",
          "经过时间 = 参考在走（≥ 5°/s）时肘在这一档里的秒数。看哪里是位置固定的紧点（事件率高，不是因为在那里待得久）。", "",
          "| 角度档 | 往上：经过 s / 事件 / 每秒 | 往上停的中位 s | 往下：经过 s / 事件 / 每秒 | 往下停的中位 s |", "| --- | --- | --- | --- | --- |"]
    for lo in range(8, 112, 4):
        cells = []
        for dname in ("抬", "放"):
            ex = expo.get((lo, dname), 0.0)
            ee = [e for e in events if lo <= e["ang"] < lo + 4 and e["dir"] == dname]
            cells.append(f"{ex:.1f} / {len(ee)} / {len(ee) / ex:.1f}" if ex >= 1.0 else (f"{ex:.1f} / {len(ee)} / —"))
            cells.append(f"{np.median([e['dur'] for e in ee]):.2f}" if ee else "—")
        if any(expo.get((lo, dd), 0) >= 0.5 for dd in ("抬", "放")):
            L.append(f"| {lo}～{lo + 4}° | " + " | ".join(cells) + " |")
    # F：80° 附近两个方向都卡（留给机械、线束检查）
    F_ = sorted([e for e in events if 76 <= e["ang"] < 84], key=lambda e: (e["dir"], -e["dur"]))
    L += ["", "## 6. 76～84° 两个方向的事件（留给机械和线束检查）", "",
          f"往上 {sum(1 for e in F_ if e['dir'] == '抬')} 个、往下 {sum(1 for e in F_ if e['dir'] == '放')} 个。下面每个方向列停得最久的 10 个。", ""] + head
    for dname in ("抬", "放"):
        L += [row(e) for e in [e for e in F_ if e["dir"] == dname][:10]]
    (HERE / "a2_elbow_events.md").write_text("\n".join(L) + "\n", encoding="utf-8")
    print("events", len(events), "runs", nrun)


if __name__ == "__main__":
    main()
