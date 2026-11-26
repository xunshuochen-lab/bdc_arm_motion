"""离线分析（只读记录，不改程序和参数）：判卡判据在整段轨迹上的回放——什么时候触发、触发时关节在干什么。

    python criteria_replay.py              # → criteria_replay.md、criteria_triggers.csv（事件之外的触发）、criteria_events.csv（每个事件各判据的触发时间）

只做右手肘（第二只 0x403）。每种判据都按 arm_test.py 的状态机走：条件连续满足“确认时间”才算触发，
条件不满足时撤掉，撤掉后 150 ms 内不再触发（锁定）。只记触发时刻，不施加补偿。

判据：
- 旧       原地不动（落后 > 0.3°、60 ms 速度 < 8°/s、峰峰 < 0.8°；慢于 30°/s 时要落后 > 2.5° 才定方向），确认 40 ms
- 新       旧 或（参考 ≥ 5°/s、落后在运动方向上 > 3°、速度 < 参考一半），确认 40 ms
- 位移     往回看一个窗（参考走 1.5° 的时间，0.06～0.30 s）：参考走了 ≥ 1°、实际不到它的三成、落后 > 0.5°；确认 0 / 40 ms
- 进度     同“位移”，但拿“正常跟随时本来该走多少”来比：参考过一个一阶惯性（时间常数 τ）当作预期位置，
           预期在窗内走了 ≥ 1°、实际不到它的三成、实际比预期落后 > 0.5°；确认 0 / 20 ms。
           τ 是每个关节的常数：假手臂就是 80 ms 的一阶惯性；实机右肘取 20 ms（基线里拟合的滞后 0～35 ms）。

触发时关节在干什么（按离线事件表和跟随比分类，实机）：
- 真实落后停住   触发时刻落在事件表的某个事件里（开始落后 − 20 ms ～ 开始持续移动）
- 刚脱开在追     事件结束（肘开始持续移动）后 0.15 s 内
- 换向           参考速度过零前后 ±0.15 s
- 已经超前       实际比扣掉滞后的参考超前 > 0.5°
- 短停或小落后   触发时或随后 0.1 s 内离线跟随比 < 0.3，但不够事件门限（停 < 0.06 s 或落后 < 1°）
- 正常跟随       其余
"""
from __future__ import annotations

import argparse
import csv
import glob
import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(ROOT / "win"))
sys.path.insert(0, str(HERE))
import arm_protocol as proto  # noqa: E402
import show_merge as sm  # noqa: E402
from analyze_run import load, hw_time  # noqa: E402
import a2_elbow_events as ae  # noqa: E402

LOGS = ROOT / "logs" / "arm24"
JN = "a2_elbow"
DT = 0.005
LOCKOUT = 0.150
TAU = {"real": 0.020, "fake": 0.080}
CRIT = [("old", "旧（原地不动）", 0.040), ("new", "新（加了按落后）", 0.040), ("disp", "位移，确认 0", 0.0), ("disp", "位移，确认 40 ms", 0.040),
        ("prog", "进度，确认 0", 0.0), ("prog", "进度，确认 20 ms", 0.020)]
FAKE = [("fake/run_show_20261106_173722.csv", "偏慢"), ("fake/run_show_20261106_173758.csv", "偏快")]


def conditions(th, pos, ref, v, tau):
    """逐帧算四种判据的条件是否满足。"""
    n = len(th)
    out = {k: np.zeros(n, bool) for k in ("old", "new", "disp", "prog")}
    xm = np.zeros(n)
    xm[0] = pos[0]
    for k in range(1, n):
        a = 1.0 - np.exp(-(th[k] - th[k - 1]) / tau)
        xm[k] = xm[k - 1] + (ref[k] - xm[k - 1]) * a
    for k in range(2, n):
        q = k
        while q > 0 and th[k] - th[q] < ae.STICK_WINDOW:
            q -= 1
        tt, pp_ = th[q:k + 1] - th[k], pos[q:k + 1]
        den = np.sum((tt - tt.mean()) ** 2)
        v_st = float(np.sum((tt - tt.mean()) * (pp_ - pp_.mean())) / den) if den > 0 else 0.0
        pp = float(np.ptp(pp_))
        lag = ref[k] - pos[k]
        if abs(v[k]) >= ae.STICK_MIN_VREF:
            sdir = 1 if v[k] > 0 else -1
        elif abs(lag) > ae.HOLD_ASSIST:
            sdir = 1 if lag > 0 else -1
        else:
            sdir = 0
        old = sdir != 0 and lag * sdir > ae.STICK_LAG and abs(v_st) < ae.STICK_VEL and pp < ae.STILL_PP
        out["old"][k] = old
        out["new"][k] = old or (abs(v[k]) >= ae.RESCUE_VMIN and sdir * v[k] > 0 and lag * sdir > ae.RESCUE_LAG and v_st * sdir < 0.5 * abs(v[k]))
        if abs(v[k]) >= ae.RESCUE_VMIN:
            s = 1 if v[k] > 0 else -1
            w = min(0.30, max(0.06, 1.5 / abs(v[k])))
            q2 = k
            while q2 > 0 and th[k] - th[q2] < w:
                q2 -= 1
            d_act = (pos[k] - pos[q2]) * s
            d_ref = (ref[k] - ref[q2]) * s
            out["disp"][k] = d_ref >= 1.0 and d_act < 0.3 * d_ref and lag * s > 0.5
            d_exp = (xm[k] - xm[q2]) * s
            out["prog"][k] = d_exp >= 1.0 and d_act < 0.3 * d_exp and (xm[k] - pos[k]) * s > 0.5
    return out


def triggers(th, cond, delay):
    """状态机：连续满足 delay 秒触发；不满足就撤，撤后锁定 150 ms。返回 [(触发帧, 撤掉帧)]。"""
    out, on, since, lock, k_on = [], False, None, -1e9, None
    for k in range(len(th)):
        if cond[k]:
            if not on and th[k] >= lock:
                since = since if since is not None else th[k]
                if th[k] - since >= delay:
                    on, k_on = True, k
        else:
            if on:
                out.append((k_on, k))
                on, lock = False, th[k] + LOCKOUT
            since = None
    if on:
        out.append((k_on, len(th) - 1))
    return out


def offline(th, pos, ref, t0, t1):
    """均匀网格上的离线量：扣滞后的跟随比、换向、相对平移参考的超前。"""
    tt = np.arange(t0, t1, DT)
    A, R = np.interp(tt, th, pos), np.interp(tt, th, ref)
    n = len(tt)
    best, tau = None, 0
    for sh in range(0, 21):
        Rs = np.r_[np.full(sh, R[0]), R[:n - sh]]
        e = float(np.mean((A - Rs) ** 2))
        if best is None or e < best:
            best, tau = e, sh
    Rs = np.r_[np.full(tau, R[0]), R[:n - tau]]
    VR = np.zeros(n)
    VR[2:-2] = (Rs[4:] - Rs[:-4]) / (4 * DT)
    aV, sg = np.abs(VR), np.sign(VR)
    h = np.clip(np.round(np.clip(0.75 / np.maximum(aV, 1e-6), 0.03, 0.15) / DT).astype(int), 6, 30)
    idx = np.arange(n)
    lo, hi = np.clip(idx - h, 0, n - 1), np.clip(idx + h, 0, n - 1)
    dA, dR = A[hi] - A[lo], Rs[hi] - Rs[lo]
    valid = dR * sg >= 0.3
    ratio = np.where(valid, dA * sg / np.where(valid, np.abs(dR), 1.0), np.nan)
    near_rev = np.zeros(n, bool)
    k15 = int(0.15 / DT)
    for a, b in ae.runs_of(aV < 2.0):
        near_rev[max(0, a - k15):min(n, b + k15)] = True
    for i in np.where(np.diff(np.sign(VR)) != 0)[0]:
        near_rev[max(0, i - k15):min(n, i + k15)] = True
    return tt, ratio, near_rev, (A - Rs) * sg, aV


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--glob", default="run_show_2026110[67]_*.json", help="logs/arm24 下要回放的记录")
    ap.add_argument("--out", default="criteria_replay", help="输出文件名前缀（<前缀>.md、<前缀>_triggers.csv、<前缀>_events.csv）")
    ap.add_argument("--tau", type=float, default=TAU["real"], help="实机右肘“进度”判据的时间常数 s")
    ap.add_argument("--no-fake", action="store_true", help="不做假手臂那张表")
    args = ap.parse_args()
    TAU["real"] = args.tau
    default = args.out == "criteria_replay"
    phys, read, _, _ = sm.a2_pitch_tables()
    phys, read = np.array(phys), np.array(read)
    trig_rows = []
    # ---------- 假手臂：乱动段里各判据触发多少次（都是误触发）
    fake_tab = {}
    for rel, ver in ([] if args.no_fake else FAKE):
        meta, data = load(LOGS / rel)
        js = {j.name: j for j in proto.joints_for(meta)}
        j = js[JN]
        d = data[j.reply_id]
        base = (meta["joints"].get(JN) or {}).get("base_deg") or 0.0
        th = hw_time(d, d["t"])
        ts = next(e["t"] for e in meta["events"] if e["event"] == "segment" and e["type"] == "TrajLine")
        pos, ref = d["pos"] * j.deg_per_count + base, d["p_ref"] * j.deg_per_count + base
        v = d["v_ff"] * proto.SPEED_RAW_COUNTS_PER_S * j.deg_per_count
        m = (th >= ts + 4.4) & (th < ts + 24.4)
        for tau_name in ("fake", "real"):
            cond = conditions(th[m], pos[m], ref[m], v[m], TAU[tau_name])
            for key, lab, delay in CRIT:
                if key != "prog" and tau_name == "real":
                    continue
                tr = triggers(th[m], cond[key], delay)
                runs = ae.runs_of(cond[key])
                fake_tab[(ver, lab + (f"（τ = {TAU[tau_name] * 1000:.0f} ms）" if key == "prog" else ""))] = (
                    len(runs), sum(1 for a, b in runs if b - a >= 8), len(tr))        # ≥ 40 ms = 连续 8 帧
    # ---------- 实机：全部连续轨迹记录
    det = {lab: [] for _, lab, _ in CRIT}          # 每个事件：(方向, 开始落后时参考速度, 触发相对开始落后的时间 or nan, 角度, 记录, 轨迹时间)
    cls = {lab: {} for _, lab, _ in CRIT}          # 事件之外的触发按类别计数
    motion_sec, nrun, nev = 0.0, 0, 0
    per_run = []
    for jf in sorted(glob.glob(str(LOGS / args.glob))):
        meta = json.loads(Path(jf).read_text(encoding="utf-8"))
        if not any(e.get("type") == "TrajLine" for e in meta["events"] if e["event"] == "segment"):
            continue
        csv_path = Path(jf).with_suffix(".csv")
        events, expo = ae.analyze(csv_path, phys, read)
        if expo is None:
            continue
        nrun += 1
        nev += len(events)
        rid = csv_path.stem.replace("run_show_", "")
        meta, data = load(csv_path)
        js = {j.name: j for j in proto.joints_for(meta)}
        j = js[JN]
        d = data[j.reply_id]
        base = (meta["joints"].get(JN) or {}).get("base_deg") or 0.0
        th = hw_time(d, d["t"])
        segs = [e for e in meta["events"] if e["event"] == "segment"]
        k = next(i for i, e in enumerate(segs) if e["type"] == "TrajLine")
        ts = segs[k]["t"]
        te = segs[k + 1]["t"] if k + 1 < len(segs) else th[-1]
        ab = next((e["t"] for e in meta["events"] if e["event"] == "abort_hold"), None)
        if ab is not None:
            te = min(te, ab - 0.3)
        pos, ref = d["pos"] * j.deg_per_count + base, d["p_ref"] * j.deg_per_count + base
        v = d["v_ff"] * proto.SPEED_RAW_COUNTS_PER_S * j.deg_per_count
        m = (th >= ts + 0.3) & (th < te)
        thm = th[m]
        cond = conditions(thm, pos[m], ref[m], v[m], TAU["real"])
        tt, ratio, near_rev, lead_s, aV = offline(th, pos, ref, ts + 0.3, te)
        motion_sec += float((aV >= 5).sum() * DT)
        ev_iv = [(ts + e["t"] - 0.02, ts + e["t"] + e["dur"], e) for e in events]
        for key, lab, delay in CRIT:
            tr = triggers(thm, cond[key], delay)
            t_tr = np.array([thm[a] for a, _ in tr])
            t_off = np.array([thm[b] for _, b in tr])
            used = np.zeros(len(tr), bool)
            for a0, a1, e in ev_iv:
                hit = np.where((t_off >= a0) & (t_tr <= a1))[0]      # 触发状态和事件有重叠（事件开始前已经触发的算 0）
                used[hit] = True
                det[lab].append((e["dir"], e["vref_need"], max(0.0, t_tr[hit[0]] - (a0 + 0.02)) if len(hit) else np.nan, e["ang"], rid, e["t"]))
            for i, (a, b) in enumerate(tr):
                if used[i]:
                    continue
                g = min(len(tt) - 1, max(0, int(round((thm[a] - tt[0]) / DT))))
                if any(0 <= thm[a] - a1 <= 0.15 for _, a1, _ in ev_iv):
                    c = "刚脱开在追"
                elif near_rev[g]:
                    c = "换向"
                elif lead_s[g] > 0.5:
                    c = "已经超前"
                elif np.nanmin(np.r_[ratio[g:g + 21], 9.0]) < 0.3:      # 触发时或随后 0.1 s 内离线跟随比 < 0.3
                    c = "短停或小落后"
                else:
                    c = "正常跟随"
                cls[lab][c] = cls[lab].get(c, 0) + 1
                trig_rows.append({"run": rid, "crit": lab, "t": thm[a] - ts, "class": c, "ang": float(pos[m][a]), "vref": float(v[m][a]),
                                  "lag": float(ref[m][a] - pos[m][a]), "held_s": float(thm[b] - thm[a])})
        per_run.append((rid, Path(meta["args"].get("script") or "").stem.replace("_traj_map", ""), len(events), float((aV >= 5).sum() * DT)))
        print(rid, len(events), flush=True)
    with open(HERE / ("criteria_triggers.csv" if default else f"{args.out}_triggers.csv"), "w", newline="", encoding="utf-8-sig") as f:
        w = csv.DictWriter(f, fieldnames=list(trig_rows[0]))
        w.writeheader()
        w.writerows(trig_rows)

    with open(HERE / ("criteria_events.csv" if default else f"{args.out}_events.csv"), "w", newline="", encoding="utf-8-sig") as f:      # 每个事件各判据的触发时间（s，空 = 没触发）
        w = csv.writer(f)
        labs_ = [lab for _, lab, _ in CRIT]
        w.writerow(["run", "t", "dir", "ang", "vref_need"] + labs_)
        for i, r in enumerate(det[labs_[0]]):
            w.writerow([r[4], f"{r[5]:.3f}", r[0], f"{r[3]:.1f}", f"{r[1]:.1f}"] + [("" if det[lab][i][2] != det[lab][i][2] else f"{det[lab][i][2]:.3f}") for lab in labs_])
    L = ["# 判卡判据在整段轨迹上的回放（右手肘，离线）", "",
         "只读记录，程序和参数没有动。每种判据都按 `arm_test.py` 的状态机走（确认时间、撤掉后锁定 150 ms），只记触发时刻。定义见 `criteria_replay.py` 开头；事件之外的每次触发在 `criteria_triggers.csv`。", "",
         "## 1. 假手臂（没有摩擦和间隙，80 ms 一阶惯性）：乱动段 20 s 里的触发都是误触发", "",
         "| 判据 | 偏慢版：条件满足的段数 / 其中 ≥ 40 ms / 状态机触发次数 | 偏快版：段数 / ≥ 40 ms / 触发次数 |", "| --- | --- | --- |"]
    labs = []
    for (ver, lab) in fake_tab:
        if lab not in labs:
            labs.append(lab)
    for lab in labs:
        a, b = fake_tab.get(("偏慢", lab)), fake_tab.get(("偏快", lab))
        if a and b:
            L.append(f"| {lab} | {a[0]} / {a[1]} / {a[2]} | {b[0]} / {b[1]} / {b[2]} |")
    L += ["", "“进度”判据把参考过一个和关节一样快慢的一阶惯性当作预期位置。τ = 80 ms 就是假手臂自己，所以这一行为 0 是必然的；τ = 20 ms 那一行说明 τ 取小了会怎样。",
          "", f"## 2. 实机（{nrun} 次连续轨迹记录，参考在走的时间共 {motion_sec:.0f} s，事件表 {nev} 个事件）", "",
          "事件之内：从开始落后到第一次触发的时间。事件之外：触发时关节在干什么。旧、新判据在“换向”那一列的触发大多是停住补偿（参考停下或很慢、落后 > 2.5° 时按落后方向推），是设计里的功能，不算误触发。", "",
          "| 判据 | 事件里触发 中位 / 90% | 事件里没触发 | 事件之外的触发：正常跟随 / 刚脱开在追 / 换向 / 已经超前 / 短停或小落后 | 正常跟随时触发（每分钟运动） |", "| --- | --- | --- | --- | --- |"]
    for _, lab, _ in CRIT:
        x = np.array([r[2] for r in det[lab]])
        ok = x[x == x]
        c = cls[lab]
        tot = sum(c.values())
        L.append(f"| {lab}{f'（τ = {TAU[chr(114) + chr(101) + chr(97) + chr(108)] * 1000:.0f} ms）' if lab.startswith('进度') else ''} | {np.median(ok) * 1000:.0f} / {np.percentile(ok, 90) * 1000:.0f} ms | {100 * (1 - len(ok) / len(x)):.0f}% | "
                 f"{c.get('正常跟随', 0)} / {c.get('刚脱开在追', 0)} / {c.get('换向', 0)} / {c.get('已经超前', 0)} / {c.get('短停或小落后', 0)} | {c.get('正常跟随', 0) / motion_sec * 60:.1f} |")
    L += ["", "按方向和速度（事件里触发的中位时间 ms，括号里是没触发的比例）：", "",
          "| 判据 | 往上 < 30°/s | 往上 ≥ 30°/s | 往下 < 30°/s | 往下 ≥ 30°/s |", "| --- | --- | --- | --- | --- |"]
    for _, lab, _ in CRIT:
        cells = []
        for dname, f in (("抬", lambda vv: vv < 30), ("抬", lambda vv: vv >= 30), ("放", lambda vv: vv < 30), ("放", lambda vv: vv >= 30)):
            x = np.array([r[2] for r in det[lab] if r[0] == dname and f(r[1])])
            ok = x[x == x]
            cells.append(f"{np.median(ok) * 1000:.0f}（{100 * (1 - len(ok) / len(x)):.0f}%）" if len(ok) else "—")
        L.append(f"| {lab} | " + " | ".join(cells) + " |")
    if default:
        L += ["", "## 3. 57° 和 91° 那几次", "", "| 事件 | " + " | ".join(lab for _, lab, _ in CRIT) + " |", "| --- |" + " --- |" * len(CRIT)]
    picks = [("20261106_152157", 1.7, "打招呼 0.8 倍 57.3° 往上（15:21）"), ("20261106_153844", 29.8, "整套 56.7° 往上（15:38）"), ("20261106_154134", 31.3, "整套 56.8° 往上（15:41）"),
             ("20261106_172738", 19.8, "偏快版 90.8° 往上（17:27）"), ("20261107_171949", 19.8, "偏快版 90.6° 往上（11-07 17:19）")]
    for rid, t0, name in (picks if default else []):
        cells = []
        for _, lab, _ in CRIT:
            r = [x for x in det[lab] if x[4] == rid and abs(x[5] - t0) < 0.15]
            cells.append((f"{r[0][2] * 1000:+.0f} ms" if r[0][2] == r[0][2] else "没触发") if r else "—")
        L.append(f"| {name} | " + " | ".join(cells) + " |")
    L += ["", "回放的限制：实机上当时生效的判据触发之后推力就变了，所以候选判据在“事件里第一次触发”之后的时刻只能看个大概；日志里没有直接记录 `stick_on`。"]
    L += ["", "## 各次记录", "", "| 记录 | 编排 | 事件数 | 参考在走的秒数 |", "| --- | --- | --- | --- |"] + [f"| {a} | {b} | {c} | {d:.0f} |" for a, b, c, d in per_run]
    (HERE / f"{args.out}.md").write_text("\n".join(L) + "\n", encoding="utf-8")
    print("written", nrun, nev, motion_sec)


if __name__ == "__main__":
    main()
