"""分析 arm_test.py multi（多关节同时运动）的一次记录：每个关节每段的指标 + 每个关节一栏的图。

    python analyze_multi.py                       # logs 里最新的一次 multi
    python analyze_multi.py logs\\run_multi_xxx.csv --show
    （analyze_run.py 遇到 multi 记录会自动转到这里，所以 python analyze_run.py --joint multi --show 也行）
"""
from __future__ import annotations

import argparse
import json
import os
import sys
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import arm_protocol as proto  # noqa: E402
from analyze_run import LOG_DIR, hw_time, load  # noqa: E402

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei"]
plt.rcParams["axes.unicode_minus"] = False


def analyze(csv_path: Path, show: bool = False, window=None) -> None:
    meta, data = load(csv_path)
    joints = {j.name: j for j in proto.joints_for(meta)}
    show_info = meta.get("show") or None
    specs = meta.get("multi") or []
    if not specs and not show_info:
        raise SystemExit(f"{csv_path.name} 不是 multi / show 记录")
    segs = [e for e in meta["events"] if e["event"] == "segment"]
    end = ("中止：" + meta["abort"] if meta.get("abort")
           else "取消：" + meta["cancel"] if meta.get("cancel") else "正常结束")
    traj = next((e for e in segs if e["type"] == "TrajLine"), None)
    if show_info and traj is not None:
        print(f"{csv_path.name}：连续轨迹编排「{show_info['title']}」，{end}")
        print(f"发送：{meta['timing']}")
        k = segs.index(traj)
        return analyze_traj(csv_path, meta, data, joints, segs, traj["t"], segs[k + 1]["t"] if k + 1 < len(segs) else None, show, window)
    if show_info:
        mv = show_info["moves"]
        names = [n for n in joints if any(m["joint"] == n for m in mv)]
        specs = [{"joint": n} for n in names]
        print(f"{csv_path.name}：编排「{show_info['title']}」，走了 {len(mv)} 步，{end}")
    else:
        print(f"{csv_path.name}：多关节同时运动，{end}")
        print("  " + "；".join(f"{joints[s['joint']].label} {s['center']:+g}±{abs(s['amp']):g}° @{s['speed']:g}°/s" for s in specs))
    print(f"发送：{meta['timing']}")

    def base_of(name):
        return (meta.get("joints", {}).get(name) or {}).get("base_deg") or 0.0

    moves = [(k, e) for k, e in enumerate(segs) if e["type"] == "Together" and e["label"].startswith("同时移到")]
    holds = [(k, e) for k, e in enumerate(segs) if e["type"] == "Hold" and k > 0 and segs[k - 1]["label"].startswith("同时移到")]

    def windows(name, t_end):
        """该关节每一步的 (编号, 起, 止, 目标)：multi 按段；show 按编排里该关节的每一步（到下一步开始或 +3 s）。"""
        if show_info:
            mine = [m for m in show_info["moves"] if m["joint"] == name]
            return [(i + 1, m["t"], min(mine[i + 1]["t"] if i + 1 < len(mine) else t_end, m["t"] + 3.0), m["to"])
                    for i, m in enumerate(mine)]
        return [(k + 1, e["t"], segs[k + 1]["t"] if k + 1 < len(segs) else t_end, e["targets"].get(name, float("nan")))
                for k, e in moves]
    series = []
    summary = []
    for s in specs:
        j = joints[s["joint"]]
        d = data.get(j.reply_id)
        if d is None:
            continue
        cpd = 1.0 / j.deg_per_count
        t = d["t"]
        base = base_of(j.name)
        pos, ref = d["pos"] / cpd + base, d["p_ref"] / cpd + base
        vff = d["v_ff"] * 64 / cpd
        th = hw_time(d, t)
        v_win = (np.interp(th + 0.01, th, pos) - np.interp(th - 0.01, th, pos)) / 0.02
        series.append((j, t, pos, ref, d))
        print(f"\n{j.label}（0x{j.reply_id:03X}）：")
        stops, maxerrs, ripples = [], [], []
        for k, t_s, t_e, tgt in windows(j.name, t[-1]):
            m = (t >= t_s) & (t < t_e)
            if not m.any() or np.abs(vff[m]).max() == 0:
                continue
            cruise = m & (np.abs(vff) > 0.8 * np.abs(vff[m]).max())
            cmd = np.mean(vff[cruise])
            stop = np.mean(np.abs(v_win[cruise]) < 0.2 * abs(cmd)) * 100
            ripple = np.std(v_win[cruise]) / abs(cmd) * 100
            err = pos[m] - ref[m]
            stops.append(stop); maxerrs.append(np.abs(err).max()); ripples.append(ripple)
            print(f"  {k:2d} {'@' + format(t_s, '.1f') + 's ' if show_info else ''}往 {tgt:+6.1f}°：巡航 实际 {np.mean(v_win[cruise]):+6.1f}°/s"
                  f" / 指令 {cmd:+6.1f}°/s，卡住 {stop:4.1f}%，速度波动 {ripple:4.0f}%，平均 PWM {np.mean(d['pwm_est'][cruise]):+6.0f}"
                  f"（积分 {np.mean(d['integ'][cruise]):+5.0f}），全段最大误差 {np.abs(err).max():.2f}°")
        finals = []
        for k, e in holds:
            t_s, t_e = e["t"], segs[k + 1]["t"] if k + 1 < len(segs) else t[-1]
            m = (t >= max(t_s, t_e - 0.5)) & (t < t_e)
            if m.any():
                finals.append(np.mean(pos[m] - ref[m]))
        summary.append((j.label, max(stops, default=float("nan")), max(ripples, default=float("nan")),
                        max(maxerrs, default=float("nan")), max((abs(x) for x in finals), default=float("nan"))))
        if finals:
            print("  停住误差（每次停住末 0.5 s）：" + " ".join(f"{x:+.2f}" for x in finals))
    print("\n汇总（各段中最差的）：")
    for lab, st, rp, me, fe in summary:
        print(f"  {lab:4s} 卡住 ≤{st:4.1f}%  速度波动 ≤{rp:3.0f}%  运动中最大误差 {me:4.2f}°  停住误差 " + (f"≤{fe:4.2f}°" if fe == fe else "—") + "")

    fig, ax = plt.subplots(len(series), 1, figsize=(14, 2.6 * len(series) + 1), sharex=True)
    ax = np.atleast_1d(ax)
    for a, (j, t, pos, ref, d) in zip(ax, series):
        a.plot(t, ref, "k--", lw=1, label="P_ref")
        a.plot(t, pos, lw=1, label="实际")
        a.set_ylabel(f"{j.label} °")
        a2 = a.twinx()
        a2.plot(t, pos - ref, color="tab:red", lw=0.6, alpha=0.6)
        a2.set_ylabel("误差 °", color="tab:red")
        a2.tick_params(axis="y", colors="tab:red")
        lim = max(2.0, np.nanpercentile(np.abs(pos - ref), 99.5) * 1.2)
        a2.set_ylim(-lim, lim)
        a.grid(alpha=0.3)
        for e in segs:
            a.axvline(e["t"], color="gray", lw=0.4, alpha=0.5)
    ax[0].legend(fontsize=8, loc="upper right")
    ax[-1].set_xlabel("s")
    fig.suptitle(f"{csv_path.name}  " + (f"编排「{show_info['title']}」" if show_info else "多关节同时运动")
                 + "（红线 = 误差，右轴）", fontsize=10)
    plt.tight_layout()
    out = csv_path.with_suffix(".png")
    plt.savefig(out, dpi=75)
    print(f"图：{out}")
    if show:
        os.startfile(out)


def _runs(mask, t, min_s):
    """mask 里连续为真、至少 min_s 秒的段：[(起点下标, 终点下标)]。"""
    out, i = [], 0
    while i < len(mask):
        if mask[i]:
            q = i
            while q < len(mask) and mask[q]:
                q += 1
            if t[q - 1] - t[i] >= min_s:
                out.append((i, q))
            i = q
        else:
            i += 1
    return out


LS_BINS = [(5, 15), (15, 30), (30, 60), (60, 100)]      # 参考速度档 °/s
LS_CATS = ("匀速", "加减速", "换向", "起停")


def lowspeed_metrics(A, R, dt=0.005, pad=0.3, sel=None, detail=False):
    """低速平滑度指标（定义见 docs/metrics.md）。A / R：均匀网格上的实际、当拍下发的参考（°）。
    - 先拟合伺服滞后（参考往后挪 0～100 ms 最贴实际），后面拿挪后的参考比：换向、起步时正常的滞后不算跟不动
      （不扣的话没有摩擦的假手臂在 5～30°/s 也会算出 30～50%）。
    - 跟随比：以该点为中心取窗（窗内参考约走 1.5°，0.06～0.30 s），实际沿指令方向走的角度 / 参考走的角度；< 0.3 = 跟不动。
    - 停顿 = 连续跟不动 ≥ 0.04 s；脱卡峰速 = 停顿结束后 0.2 s 内沿指令方向的最大速度；一跳 = 到速度回落到参考以下走的角度。
    - 分类：有意停住（|VR| < 2°/s ≥ 0.25 s）/ 换向（过零 ±0.15 s）/ 起停（停住前后 0.15 s）/ 匀速（±0.08 s 内方向不变、变化 ≤ 25%）/ 加减速。
    sel：只统计这些采样点（分段评分用；滞后、窗、停顿仍按整段算）。
    另给 实际 / 参考 的平均速度比（v_ratio）和速度波动（v_ripple = 实际速度标准差 / 参考平均速度，±30 ms 差分）。
    速度合格占比（v_ok）：实际速度（±30 ms 差分，沿指令方向）在指令速度 0.5～1.5 倍以内的时间占比，越高越接近匀速。
    脱开后多走量（over100）：停顿结束前后（−150～+100 ms）任取 100 ms，实际沿运动方向走的角度 − 当拍参考走的角度，取最大的那一段；
    不受常值位置偏差影响，用来评价撤力。
    detail=True 时多返回逐点的 {跟不动, 方向, 挪后的参考}。
    返回 (滞后 s, [每档 × 每类（含“全部”）一行])。"""
    n = len(A)
    best, tau = None, 0
    for sh in range(0, 21):
        Rs = np.r_[np.full(sh, R[0]), R[:n - sh]]
        e = float(np.mean((A - Rs) ** 2))
        if best is None or e < best:
            best, tau = e, sh
    Rs = np.r_[np.full(tau, R[0]), R[:n - tau]]
    VR = np.zeros(n)
    VR[2:-2] = (Rs[4:] - Rs[:-4]) / (4 * dt)
    aV, sg = np.abs(VR), np.sign(VR)
    kp = int(pad / dt)
    core = np.zeros(n, bool)
    core[kp:n - kp] = True
    if sel is not None:
        core &= sel
    h = np.clip(np.round(np.clip(0.75 / np.maximum(aV, 1e-6), 0.03, 0.15) / dt).astype(int), 6, 30)
    idx = np.arange(n)
    lo, hi = np.clip(idx - h, 0, n - 1), np.clip(idx + h, 0, n - 1)
    dA, dR = A[hi] - A[lo], Rs[hi] - Rs[lo]
    valid = dR * sg >= 0.3
    ratio = np.where(valid, dA * sg / np.where(valid, np.abs(dR), 1.0), np.nan)
    hold, near_rev, near_hold = np.zeros(n, bool), np.zeros(n, bool), np.zeros(n, bool)
    k15, k8 = int(0.15 / dt), int(0.08 / dt)
    idx_t = np.arange(n) * dt
    for a, b in _runs(aV < 2.0, idx_t, 0.0):
        if (b - a) * dt >= 0.25:
            hold[a:b] = True
            near_hold[max(0, a - k15):a] = True
            near_hold[b:min(n, b + k15)] = True
        else:
            near_rev[max(0, a - k15):min(n, b + k15)] = True
    for i in np.where(np.diff(np.sign(VR)) != 0)[0]:
        if not hold[i]:
            near_rev[max(0, i - k15):min(n, i + k15)] = True
    win = np.lib.stride_tricks.sliding_window_view(np.pad(VR, k8, mode="edge"), 2 * k8 + 1)
    same = (win * sg[:, None] > 0).all(axis=1)
    steady = (aV >= 5) & same & (np.ptp(np.abs(win), axis=1) <= np.maximum(0.25 * aV, 3.0))
    moving = (aV >= 5) & ~hold
    cat = np.full(n, "", dtype=object)
    cat[moving] = "加减速"
    cat[moving & steady] = "匀速"
    cat[moving & near_hold] = "起停"
    cat[moving & near_rev] = "换向"
    stall = moving & valid & (ratio < 0.3)
    V30 = np.zeros(n)
    V30[3:-3] = (A[6:] - A[:-6]) / (6 * dt)
    V60 = np.zeros(n)
    V60[6:-6] = (A[12:] - A[:-12]) / (12 * dt)
    lead_s, lead_r = (A - Rs) * sg, (A - R) * sg         # > 0：实际在参考前面（相对挪后的参考 / 当拍下发的参考）
    eps = []
    for a, b in _runs(stall & core, idx_t, 0.04 - 1e-9):
        ep = {"dur": (b - a) * dt, "peak": np.nan, "hop": np.nan, "over": np.nan,
              "secs": {(bl, c): ((aV[a:b] >= bl[0]) & (aV[a:b] < bl[1]) & ((cat[a:b] == c) if c != "全部" else True)).sum() * dt
                       for bl in LS_BINS for c in LS_CATS + ("全部",)}}
        s, e2 = sg[a], min(n - 4, b + int(0.2 / dt))
        if b + int(0.1 / dt) < n and (VR[b:b + int(0.1 / dt)] * s > 2).all():
            va = V30[b:e2] * s
            ep["peak"] = float(va.max())
            q, passed = b, False
            while q < e2:
                if V30[q] * s > aV[q]:
                    passed = True
                elif passed:
                    break
                q += 1
            ep["hop"] = float((A[q] - A[b]) * s) if passed else 0.0
            w100 = int(0.1 / dt)                    # 停顿结束前后找“100 ms 里实际比参考多走得最多”的那一段（跟随比的窗是居中的，结束点会早于真正脱开）
            ks = np.arange(max(0, b - int(0.15 / dt)), min(n - w100 - 1, b + int(0.1 / dt)))
            if len(ks):
                ep["over"] = float((((A[ks + w100] - A[ks]) - (R[ks + w100] - R[ks])) * s).max())
        eps.append(ep)
    rows = []
    for bl in LS_BINS:
        inb = core & moving & (aV >= bl[0]) & (aV < bl[1])
        for c in LS_CATS + ("全部",):
            m = inb if c == "全部" else inb & (cat == c)
            mv = m & valid
            st = mv & stall
            ee = [e for e in eps if e["secs"][(bl, c)] >= 0.04 - 1e-9]
            pk = [e["peak"] for e in ee if e["peak"] == e["peak"]]
            hp = [e["hop"] for e in ee if e["hop"] == e["hop"]]
            ov = [e["over"] for e in ee if e["over"] == e["over"]]
            f = lambda x: float(x.mean()) if len(x) else float("nan")   # noqa: E731
            rows.append({"bin": f"{bl[0]}-{bl[1]}", "cat": c, "sec": m.sum() * dt, "sec_valid": mv.sum() * dt,
                         "frac": f(stall[mv]), "longest": max((e["dur"] for e in ee), default=0.0), "n_stalls": len(ee),
                         "stalls_per_s": len(ee) / (m.sum() * dt) if m.sum() else float("nan"),
                         "stall_med": float(np.median([e["dur"] for e in ee])) if ee else float("nan"),
                         "peak_med": float(np.median(pk)) if pk else float("nan"), "peak_max": max(pk, default=float("nan")),
                         "hop_med": float(np.median(hp)) if hp else float("nan"),
                         "over100_med": float(np.median(ov)) if ov else float("nan"), "over100_max": max(ov, default=float("nan")),
                         "behind": f(lead_s[st] < -0.5), "ahead": f(lead_s[st] > 0.5),
                         "behind_sent": f(lead_r[st] < -0.5), "ahead_sent": f(lead_r[st] > 0.5),
                         "err_p95_sent": float(np.percentile(np.abs((A - R)[m]), 95)) if m.sum() else float("nan"),
                         "v_ratio": float(np.mean(V60[m] * sg[m]) / np.mean(aV[m])) if m.sum() else float("nan"),
                         "v_ripple": float(np.std(V60[m] * sg[m]) / np.mean(aV[m])) if m.sum() else float("nan"),
                         "v_ok": f((V60[m] * sg[m] >= 0.5 * aV[m]) & (V60[m] * sg[m] <= 1.5 * aV[m]))})
    if detail:
        return tau * dt, rows, {"stall": stall, "sg": sg, "Rs": Rs, "moving": moving}
    return tau * dt, rows


def load_marks(meta):
    """编排文件里的分段（"marks": [{"name", "spans": [[起, 止] 轨迹时间 s, …], "joints": [关节名…]（可省）}]）。
    按记录里的 --script 路径去读；文件找不到、或标题和记录里的不一样（后来改过）就不用。"""
    sp = (meta.get("args") or {}).get("script")
    if not sp:
        return []
    path = Path(sp) if Path(sp).is_absolute() else HERE / sp
    try:
        d = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return []
    if d.get("title") != (meta.get("show") or {}).get("title"):
        return []
    return d.get("marks") or []


def analyze_traj(csv_path, meta, data, joints, segs, ts, te, show, window=None):
    """连续轨迹编排：每个关节的跟踪误差、滞后、卡住（参考在走 > 25°/s、实际 < 8°/s 持续 ≥ 0.08 s）、
    冲（实际 > 80°/s 且比参考快 1.8 倍 + 30）、参考跳变（发出的参考跳过去又跳回来：离前后 9 帧中位数 > 0.3°）。时间从轨迹开始算。
    另外按参考速度分档打印低速平滑度（lowspeed_metrics），并存 <记录>_lowspeed.csv。"""
    dt = 0.005
    te = te if te is not None else max(d["t"][-1] for d in data.values())
    tt = np.arange(ts + 0.6, te - 0.2, dt)          # 去掉开头 0.6 s（接上回零位置）
    sm = lambda x, k: np.convolve(x, np.ones(k) / k, "same")
    series, ls_rows = [], []
    marks = load_marks(meta)
    if window:
        marks = marks + [{"name": f"窗口 {window[0]:g}～{window[1]:g} s", "spans": [list(window)]}]
    mark_out = {}                                   # 分段名 → [(关节, 滞后, 行)]
    print(f"轨迹 {te - ts:.1f} s。误差 = 实际 − 参考；滞后 = 参考往后挪多少最贴实际（第二只肩俯仰是读数）")
    for name, j in joints.items():
        d = data.get(j.reply_id)
        if d is None:
            continue
        base = (meta.get("joints", {}).get(name) or {}).get("base_deg") or 0.0
        pos, ref = d["pos"] * j.deg_per_count + base, d["p_ref"] * j.deg_per_count + base
        A, R = np.interp(tt, d["t"], pos), np.interp(tt, d["t"], ref)
        if np.ptp(R) < 0.5:
            continue
        V, VR = np.gradient(sm(A, 5), dt), np.gradient(R, dt)
        e = A - R
        lag = min(range(0, 60), key=lambda s: np.mean((A[s:] - R[:len(R) - s]) ** 2))
        m = (d["t"] > ts) & (d["t"] < te)
        # 参考跳变 = 跳过去又跳回来（离前后 9 帧中位数 > 0.3°）；发送循环偶尔晚几 ms 多走一帧的不算（单调，中位数就是它自己）
        rm = ref[m]
        med = np.median(np.lib.stride_tricks.sliding_window_view(np.pad(rm, 4, mode="edge"), 9), axis=1)
        jumps = _runs(np.abs(rm - med) > 0.3, d["t"][m], 0.0)
        stuck = _runs((np.abs(VR) > 25) & (np.abs(V) < 8), tt, 0.08)
        surge = _runs((np.abs(V) > 80) & (np.abs(V) > 1.8 * np.abs(VR) + 30), tt, 0.04)
        print(f"\n{j.label}（0x{j.reply_id:03X}）：误差 均方根 {np.sqrt(np.mean(e ** 2)):.1f}°、95% {np.percentile(np.abs(e), 95):.1f}°、"
              f"最大 {np.abs(e).max():.1f}°（{tt[np.argmax(np.abs(e))] - ts:.1f} s）；滞后 {lag * dt * 1000:.0f} ms；"
              f"参考跳变 {len(jumps)} 处")
        if stuck:
            print("  卡住：" + "  ".join(f"{tt[a] - ts:.1f}s×{tt[b - 1] - tt[a]:.2f}（在 {A[a]:+.0f}°）" for a, b in stuck[:10]))
        if surge:
            print("  冲：" + "  ".join(f"{tt[a] - ts:.1f}s {np.abs(V[a:b]).max():.0f}°/s（在 {A[a]:+.0f}°）" for a, b in surge[:10]))
        # 低速平滑度（用分析盒硬件时间戳插值）
        th = hw_time(d, d["t"])
        tau, rows = lowspeed_metrics(np.interp(tt, th, pos), np.interp(tt, th, ref), dt)
        ls_rows += [{"joint": name, "label": j.label, "mark": "", "lag_ms": tau * 1000, **r} for r in rows]
        A2, R2 = np.interp(tt, th, pos), np.interp(tt, th, ref)
        for mk in marks:
            if mk.get("joints") and name not in mk["joints"]:
                continue
            sel = np.zeros(len(tt), bool)
            for a0, a1 in mk["spans"]:
                sel |= (tt - ts >= a0) & (tt - ts < a1)
            if not sel.any():
                continue
            _, mrows = lowspeed_metrics(A2, R2, dt, sel=sel)
            ls_rows += [{"joint": name, "label": j.label, "mark": mk["name"], "lag_ms": tau * 1000, **r} for r in mrows]
            mark_out.setdefault(mk["name"], []).append((j.label, sel.sum() * dt, np.mean(np.abs((A2 - R2)[sel])), mrows))
        allc = [r for r in rows if r["cat"] == "全部" and r["sec_valid"] >= 0.15]
        if allc:
            print(f"  低速（先扣掉拟合滞后 {tau * 1000:.0f} ms；跟不动 = 窗内实际走的不到参考的三成）：")
            pc = lambda x: "—" if x != x else f"{x * 100:.0f}%"      # noqa: E731
            nm = lambda x, fmt="{:.0f}": "—" if x != x else fmt.format(x)   # noqa: E731
            for r in allc:
                st = next(x for x in rows if x["bin"] == r["bin"] and x["cat"] == "匀速")
                print(f"    {r['bin'].replace('-', '～'):>7s}°/s  运动 {r['sec']:4.1f} s  跟不动 {pc(r['frac']):>4s}"
                      f"（其中落后 {pc(r['behind'])} / 超前 {pc(r['ahead'])}；对当拍参考 {pc(r['behind_sent'])} / {pc(r['ahead_sent'])}）"
                      f"  最长停 {r['longest']:.2f} s  每秒停 {nm(r['stalls_per_s'], '{:.1f}')} 次"
                      f"  脱卡峰速 {nm(r['peak_med'])} / {nm(r['peak_max'])}°/s  一跳 {nm(r['hop_med'], '{:.1f}')}°"
                      f"  脱开后 100 ms 多走 {nm(r['over100_med'], '{:.1f}')} / {nm(r['over100_max'], '{:.1f}')}°"
                      f"  当拍误差 95% {nm(r['err_p95_sent'], '{:.1f}')}°  速度在指令 0.5～1.5 倍内 {pc(r['v_ok'])}"
                      + (f"  ｜匀速 {st['sec']:.1f} s 跟不动 {pc(st['frac'])}" if st["sec_valid"] >= 0.15 else ""))
        series.append((j, tt - ts, A, R))
    if ls_rows:
        import csv as _csv
        out_ls = csv_path.with_name(csv_path.stem + "_lowspeed.csv")
        with open(out_ls, "w", newline="", encoding="utf-8-sig") as f:
            w = _csv.DictWriter(f, fieldnames=list(ls_rows[0]))
            w.writeheader()
            w.writerows(ls_rows)
        print(f"\n低速指标（每个关节 × 速度档 × 匀速 / 加减速 / 换向 / 起停{'，以及编排里每个分段' if mark_out else ''}）：{out_ls}")
    if mark_out:
        pc = lambda x: "—" if x != x else f"{x * 100:.0f}%"      # noqa: E731
        nm = lambda x, fmt="{:.0f}": "—" if x != x else fmt.format(x)   # noqa: E731
        print("\n分段评分（编排文件里的 marks；滞后、窗和停顿按整段算，只统计落在分段里的采样点）：")
        for mname, items in mark_out.items():
            print(f"  【{mname}】")
            for label, sec, err, mrows in items:
                shown = False
                for r in mrows:
                    if r["cat"] != "全部" or r["sec_valid"] < 0.15:
                        continue
                    st = next(x for x in mrows if x["bin"] == r["bin"] and x["cat"] == "匀速")
                    shown = True
                    print(f"    {label:6s} {r['bin'].replace('-', '～'):>7s}°/s  运动 {r['sec']:4.1f} s（匀速 {st['sec']:4.1f} s）  跟不动 {pc(r['frac']):>4s}"
                          f"（落后 {pc(r['behind_sent'])} / 超前 {pc(r['ahead_sent'])}，对当拍参考）  最长停 {r['longest']:.2f} s  每秒停 {nm(r['stalls_per_s'], '{:.1f}')} 次"
                          f"  一跳 {nm(r['hop_med'], '{:.1f}')}°  脱开后 100 ms 多走 {nm(r['over100_med'], '{:.1f}')} / {nm(r['over100_max'], '{:.1f}')}°"
                          f"  脱卡峰速 {nm(r['peak_max'])}°/s  实际 / 参考速度 {nm(r['v_ratio'], '{:.2f}')}  速度波动 {pc(r['v_ripple'])}"
                          f"  速度在指令 0.5～1.5 倍内 {pc(r['v_ok'])}  当拍误差 95% {nm(r['err_p95_sent'], '{:.1f}')}°")
                if not shown:
                    print(f"    {label:6s} 参考基本不动 {sec:.1f} s，平均离参考 {err:.1f}°")
    fig, ax = plt.subplots(len(series), 1, figsize=(14, 2.2 * len(series) + 1), sharex=True)
    ax = np.atleast_1d(ax)
    for a, (j, t, A, R) in zip(ax, series):
        a.plot(t, R, "k--", lw=1, label="P_ref")
        a.plot(t, A, lw=1, label="实际")
        a.set_ylabel(f"{j.label} °")
        a2 = a.twinx()
        a2.plot(t, A - R, color="tab:red", lw=0.6, alpha=0.6)
        a2.set_ylabel("误差 °", color="tab:red")
        a2.tick_params(axis="y", colors="tab:red")
        lim = max(2.0, np.nanpercentile(np.abs(A - R), 99.5) * 1.2)
        a2.set_ylim(-lim, lim)
        a.grid(alpha=0.3)
    ax[0].legend(fontsize=8, loc="upper right")
    ax[-1].set_xlabel("s（从轨迹开始）")
    fig.suptitle(f"{csv_path.name}  连续轨迹（红线 = 误差，右轴）", fontsize=10)
    plt.tight_layout()
    out = csv_path.with_suffix(".png")
    plt.savefig(out, dpi=75)
    print(f"\n图：{out}")
    if show:
        os.startfile(out)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("csv", nargs="?", help="multi 记录；不给就用最新的一次")
    ap.add_argument("--show", action="store_true", help="画完用系统看图程序打开")
    ap.add_argument("--arm", choices=["1", "2", "3", "4", "23", "24"], default="1", help="不给 csv 时在哪只手臂的记录里找（N = logs/armN）")
    ap.add_argument("--window", help="连续轨迹：另外只评这一段，'起,止'（轨迹时间 s），例如胸前乱动的乱动段 4.4,24.4；不给就只评整段和编排里的分段")
    a = ap.parse_args()
    if a.csv:
        path = Path(a.csv)
    else:
        d = LOG_DIR / f"arm{a.arm}" if a.arm != "1" else LOG_DIR
        logs = [p for p in list(d.glob("run_multi_*.csv")) + list(d.glob("run_show_*.csv"))
                if p.with_suffix(".json").exists()]      # 只要原始记录（有同名 json）；*_lowspeed.csv 之类的分析结果不算
        if not logs:
            raise SystemExit("logs 里没有 run_multi_*.csv / run_show_*.csv")
        path = max(logs, key=lambda p: p.stat().st_mtime)
    analyze(path, a.show, tuple(float(x) for x in a.window.split(",")) if a.window else None)


if __name__ == "__main__":
    main()
