"""肘的匀速扫描（连续轨迹编排）：肩部固定，肘在两个角度之间以几档恒定速度来回，专门看“指令匀速时关节能不能匀速走”。

    python elbow_sweep.py chest      # A：两只手，胸前姿势，慢退出 → ../shows/sim/sweep_chest_exit40_traj.json、hw/sweep_chest_exit40_traj_map.json
    python elbow_sweep.py chest --exit-peak 0   # A 原来的退出（1.0 s，肘约 91°/s）→ sweep_chest_traj.json、hw/sweep_chest_traj_map.json
    python elbow_sweep.py hello      # C：只动右手，打招呼的姿势（右手肘 45～70°，57° 紧段）→ sweep_hello_traj.json、hw/sweep_hello_traj_map.json
    python elbow_sweep.py cross      # 右手肘往下过 79° 的姿势对照（只动右手）→ sweep_cross79_traj.json、hw/sweep_cross79_traj_map.json

chest（两只手一样的动作）：
- 进出和胸前乱动一样：先弯肘到 25°、抬肩滚转到 30°（同时肩俯仰到位）、肩滚转到 --roll、肘快速通过小臂水平那段到下端；结尾反过来。
- 退出时肘从下端放回 25° 那一段默认放慢到最快 --exit-peak（40）°/s，各关节同步；扫描段不变。右手肘往下过 79～80° 会停一下，
  参考快（原来约 91°/s）时落后越攒越多，脱开后掉得快（2026-11-18 16:07 超过 350°/s 中止）。
- 姿势：肩滚转 --roll（默认 40°）、肩俯仰 右手真实 20° / 左手 18°（实机文件里右手换成读数）、大臂 0°、小臂 0°。
- 肘在 --lo～--hi（默认 86～106°）之间来回，每趟：余弦加速 --ramp s → 匀速 → 余弦减速，两端各停 --dwell s。
- 下端的肘负载系数要 ≤ 0.85（胸前乱动的筛选值；默认姿势下端 0.77）：两端是从停住起步，负载大了推不动。
hello（只动右手，左手停在回零位置）：
- 进入、收回照搬打招呼编排（flow_hello）里右手的原动作：进入到第一个挥手的最低点（约 3.0 s），收回从最后一个最低点（约 5.5 s）开始。
- 中间肩部停在打招呼的姿势（肩滚转 55°、肩俯仰读数 16.2 = 真实约 32°、大臂 42°、小臂 −12°），右手肘在 45～70° 之间匀速来回。
  这个姿势肘负载系数 0.72～0.89，下端从停住往上起步有卡住中止的风险。

cross（只动右手，左手停在回零位置）：
- 肩部依次固定在 --poses 的几个姿势（默认两个：A 的退出姿势 40/20/0/0；chest_big_2 里往下过 79° 顺的姿势 43/28/−18/26）。
- 每个姿势里右手肘从 --tops（默认 88°、94°）各 --passes 次，用同样的参考（余弦加速 → --down-speed 匀速 → 余弦减速）放到 --bottom（72°），
  再以 --up-speed 回到起点。参考只比 79° 低 7°，肘卡在 79° 时落后有上限。换姿势时肘停在下端；最后从下端直接放回，不再往下经过 79°。
- 分段：姿势N 88→72° 下行、姿势N 94→72° 下行、姿势N 上行、进出。结果用 analysis/stick_slip/stall_cross.py 看。

速度档 --speeds "速度x来回趟数,…"（默认 chest "10x2,20x3,40x5"，hello "10x2,20x2,40x3"）。
chest 加 --name 另起文件名：python elbow_sweep.py chest --speeds "30x4,40x4,60x6,80x8" --name sweep_chest_mid（30～80°/s 的扫描）。
编排文件里带 "marks"（上行 / 下行 各速度的匀速段、端点停留、进出），analyze_run.py 会按分段评分。
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np
from scipy.interpolate import PchipInterpolator

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "win"))
import arm_test as at  # noqa: E402
import arm_protocol as proto  # noqa: E402
import show_merge as sm  # noqa: E402
import show_random as sr  # noqa: E402

SHOWS = HERE.parent / "shows"
CFG = HERE.parent / "config"
DT = 0.01
REALS = ["shoulder_roll", "shoulder_pitch", "elbow", "upper_arm", "forearm"]
PITCH = {"2": 20.0, "4": 18.0}                    # 胸前姿势的肩俯仰（真实角度）
T_PRE, T_IN, T_S = 0.6, 1.4, 2.4                  # s：弯肘到 25°、到过渡姿势（肩滚转 30°）、到扫描姿势
X_ENTRY, X_PRE, X_HOME = 1.0, 1.6, 2.2            # s：扫描结束后 回到过渡姿势、放下肩滚转、肘伸回


def pass_profile(p0, p1, v, ramp):
    """从 p0 匀速走到 p1：余弦加速 ramp 秒 → 匀速 v → 余弦减速。返回 (每 DT 一个点（不含起点）, 匀速段起止相对时间)。"""
    D, s = abs(p1 - p0), (1 if p1 > p0 else -1)
    tr = min(ramp, D / v)                              # 行程太短时缩短加减速
    tc = (D - v * tr) / v
    T = 2 * tr + tc

    def dist(t):
        if t <= tr:
            return v * (t / 2 - tr / (2 * math.pi) * math.sin(math.pi * t / tr))
        if t <= tr + tc:
            return v * tr / 2 + v * (t - tr)
        u = T - t
        return D - v * (u / 2 - tr / (2 * math.pi) * math.sin(math.pi * u / tr))
    n = int(round(T / DT))
    return [p0 + s * dist(min(T, k * DT)) for k in range(1, n + 1)], (tr, tr + tc), n * DT


def sweeps(lo, hi, plan, ramp, dwell, t0):
    """从下端出发的整套扫描。返回 (点列（不含起点）, marks 字典 名字 → [[起, 止]…]（绝对时间）, 结束时间)。"""
    pts, marks, t = [], {}, t0
    for v, trips in plan:
        for _ in range(trips):
            for a, b, name in ((lo, hi, "上行"), (hi, lo, "下行")):
                seg, (c0, c1), T = pass_profile(a, b, v, ramp)
                pts += seg
                marks.setdefault(f"{name} {v:g}°/s", []).append([round(t + c0, 3), round(t + c1, 3)])
                t += T
                nd = int(round(dwell / DT))
                pts += [b] * nd
                marks.setdefault("端点停留", []).append([round(t + 0.1, 3), round(t + nd * DT, 3)])
                t += nd * DT
    return pts, marks, t


def parse_plan(text):
    return [(float(a), int(b)) for a, b in (x.split("x") for x in text.split(","))]


def report(name, S, marks, arms):
    n = max(len(v) for v in S.values())
    print(f"{name}：{(n - 1) * DT:.1f} s")
    for k, v in S.items():
        v = np.array(v)
        if np.ptp(v) < 0.5:
            continue
        sp = np.abs(np.diff(v)) / DT
        ac = np.abs(np.diff(v, 2)) / DT ** 2
        print(f"  {k:18s} {v.min():+6.1f}～{v.max():+6.1f}°  最快 {sp.max():4.0f}°/s  最大加速度 {ac.max():5.0f}°/s²")
    print("  各分段的秒数：" + "、".join(f"{m}  {sum(b - a for a, b in sp):.2f} s" for m, sp in marks.items()))
    for arm in arms:
        g = lambda x: np.array(S[f"a{arm}_{x}"])   # noqa: E731
        r, p, e, u = g("shoulder_roll"), g("shoulder_pitch"), g("elbow"), g("upper_arm")
        K = np.array([sr.elbow_load4(*x) for x in zip(r, p, e, u)])
        L = np.array([sr.ua_load3(*x, arm) for x in zip(r, p, e, u)])
        tt = np.arange(n) * DT
        sw = np.zeros(n, bool)
        for m, sp in marks.items():
            if m.startswith(("上行", "下行", "端点")):
                for a, b in sp:
                    sw |= (tt >= a) & (tt <= b)
        leg = (p < sr.PITCH_BODY2_FAST) & (e > sr.ELBOW_BODY2) & (r < sr.ROLL_BODY2_FAST) & (u < sr.UA_BODY2)
        print(f"  第{arm}只：扫描时肘负载系数 {K[sw].min():.2f}～{K[sw].max():.2f}（全程最大 {K.max():.2f}），大臂负载最大 {L.max():.2f}，贴腿姿势 {leg.sum() * DT:.2f} s")


def write(name, title, info, S_real, marks, joints_for_marks):
    """S_real：真实角度。写仿真用（真实角度）和实机用（第二只肩俯仰换成读数）两份。"""
    mk = [{"name": m, "spans": sp, "joints": joints_for_marks} for m, sp in marks.items()]
    sim = {"title": title, "说明": info, "traj": {"dt": DT, "joints": {k: [round(float(x), 3) for x in v] for k, v in S_real.items()}}, "marks": mk}
    p1 = SHOWS / "sim" / f"{name}_traj.json"
    p1.write_text(json.dumps(sim, ensure_ascii=False), encoding="utf-8")
    hw = json.loads(json.dumps(sim))
    phys, read, lo, h2 = sm.a2_pitch_tables()
    rd = [max(lo, sm.interp(x, phys, read)) for x in S_real["a2_shoulder_pitch"]]
    rd[0] = h2
    hw["traj"]["joints"]["a2_shoulder_pitch"] = [round(x, 3) for x in rd]
    hw["title"] = title + "（第二只肩俯仰已换成读数）"
    p2 = SHOWS / "sim" / "hw" / f"{name}_traj_map.json"
    p2.write_text(json.dumps(hw, ensure_ascii=False), encoding="utf-8")
    print(f"{p1}（仿真，真实角度）\n{p2}（实机）")


def chest(a):
    plan = parse_plan(a.speeds or "10x2,20x3,40x5")
    phys, read, _, h2 = sm.a2_pitch_tables()
    home = {}
    for arm in ("2", "4"):
        for j in proto.load_joints(CFG / f"arm{arm}" / "joints.csv"):
            home[f"a{arm}_{j.name}"] = at.home_deg(j)
    home["a2_shoulder_pitch"] = sm.interp(h2, read, phys)              # 回零读数对应的真实角度
    pts, marks, t_x = sweeps(a.lo, a.hi, plan, a.ramp, a.dwell, T_S + a.dwell)
    n_sw = len(pts)
    # 退出时肘从下端放回 25° 那一段（两端速度为 0 的三次曲线，最快 = 1.5 × 平均）：放慢到最快 exit_peak °/s，各关节同步
    x_entry = X_ENTRY if a.exit_peak <= 0 else max(X_ENTRY, math.ceil(1.5 * (a.lo - 25.0) / a.exit_peak / DT - 1e-9) * DT)
    slow = x_entry - X_ENTRY
    S = {}
    for arm in ("2", "4"):
        pose = {"shoulder_roll": a.roll, "shoulder_pitch": PITCH[arm], "elbow": a.lo, "upper_arm": 0.0, "forearm": 0.0}
        pre = {"shoulder_roll": 0.0, "shoulder_pitch": 14.0, "elbow": 25.0, "upper_arm": 0.0, "forearm": 0.0}
        ent = {"shoulder_roll": 30.0, "shoulder_pitch": PITCH[arm], "elbow": 25.0, "upper_arm": 0.0, "forearm": 0.0}
        for real in REALS:
            h = home[f"a{arm}_{real}"]
            ts = [0.0, T_PRE, T_IN]
            vs = [h, pre[real], ent[real]]
            if real == "elbow":                       # 小臂接近水平（负载最大）那段快速通过，过了再减速
                ts += [T_IN + 0.2, T_IN + 0.75]
                vs += [25 + 0.15 * (a.lo - 25), 25 + 0.9 * (a.lo - 25)]
            ts += [T_S, T_S + a.dwell]
            vs += [pose[real], pose[real]]
            n_in = int(round((T_S + a.dwell) / DT))
            head = list(PchipInterpolator(ts, vs)(np.arange(n_in + 1) * DT))
            mid = pts if real == "elbow" else [pose[real]] * n_sw
            xs = [0.0, 0.3, 0.3 + x_entry, 0.3 + X_PRE + slow, 0.3 + X_HOME + slow]
            ys = [pose[real], pose[real], ent[real], pre[real], h]
            n_out = int(round((X_HOME + slow + 0.3) / DT))
            tail = list(PchipInterpolator(xs, ys)(np.arange(1, n_out + 1) * DT))
            S[f"a{arm}_{real}"] = head + mid + tail
    t_end = (len(S["a2_elbow"]) - 1) * DT
    marks["进出胸前"] = [[0.0, T_S], [round(t_x + 0.3, 3), round(t_end, 3)]]
    name = a.name or (f"sweep_chest_exit{a.exit_peak:g}" if a.exit_peak > 0 else "sweep_chest")
    report(name, S, marks, ("2", "4"))
    k_x = int(round(t_x / DT))
    print(f"  扫描段 {T_S + a.dwell:.2f}～{t_x:.2f} s；退出从 {t_x + 0.3:.2f} s 开始，肘放回过渡姿势用 {x_entry:.2f} s")
    for arm in ("2", "4"):
        e = np.array(S[f"a{arm}_elbow"][k_x:])
        sp = np.abs(np.diff(e)) / DT
        top = sp[(e[:-1] >= 60.0) | (e[1:] >= 60.0)]
        print(f"  第{arm}只肘退出时最快 {sp.max():.1f}°/s，其中 {a.lo:g}→60° 这一段最快 {top.max():.1f}°/s")
    info = (f"elbow_sweep.py chest：两只手肩部固定（肩滚转 {a.roll:g}°、肩俯仰 右手真实 {PITCH['2']:g}° / 左手 {PITCH['4']:g}°、大臂 0°、小臂 0°），"
            f"肘在 {a.lo:g}～{a.hi:g}° 之间匀速来回：" + "、".join(f"{v:g}°/s × {k} 趟" for v, k in plan)
            + f"；加减速各 {a.ramp:g} s，两端各停 {a.dwell:g} s。进入同胸前乱动；"
            + (f"退出时肘放回 25° 那一段放慢到最快 {a.exit_peak:g}°/s（用 {x_entry:.2f} s，各关节同步），之后同胸前乱动。" if a.exit_peak > 0 else "退出同胸前乱动。"))
    write(name, "肘匀速扫描（胸前姿势，慢退出）" if a.exit_peak > 0 else "肘匀速扫描（胸前姿势）", info, S, marks, ["a2_elbow", "a4_elbow"])


def hello(a):
    plan = parse_plan(a.speeds or "10x2,20x2,40x3")
    lo, hi = (45.0, 70.0) if a.lo == 86.0 and a.hi == 106.0 else (a.lo, a.hi)
    src = json.loads((SHOWS / "sim" / "flow_hello_traj.json").read_text(encoding="utf-8"))["traj"]
    J = src["joints"]
    if abs(src["dt"] - DT) > 1e-9:
        raise SystemExit("flow_hello_traj.json 的 dt 不是 0.01")
    e = np.array(J["a2_elbow"])
    i_in = int(2.7 / DT) + int(np.argmin(e[int(2.7 / DT):int(3.3 / DT)]))
    i_out = int(5.2 / DT) + int(np.argmin(e[int(5.2 / DT):int(5.8 / DT)]))
    nd = int(round(a.dwell / DT))
    pts, marks, t_x = sweeps(lo, hi, plan, a.ramp, a.dwell, i_in * DT + nd * DT)
    blend = lambda p0, p1, n: [p0 + (p1 - p0) * (1 - math.cos(math.pi * k / n)) / 2 for k in range(1, n + 1)]   # noqa: E731
    S = {}
    for k, v in J.items():
        if k.startswith("a4_"):
            S[k] = None
            continue
        p_in, p_out = v[i_in], v[i_out]
        if k == "a2_elbow":
            mid = blend(p_in, lo, nd) + pts[:-nd] + blend(lo, p_out, nd)
        else:
            mid = [p_in] * (nd + len(pts) - nd) + blend(p_in, p_out, nd)
        S[k] = list(v[:i_in + 1]) + mid + list(v[i_out + 1:])
    n = len(S["a2_elbow"])
    for k, v in J.items():
        if k.startswith("a4_"):
            S[k] = [v[0]] * n                         # 左手停在回零位置
    t_end = (n - 1) * DT
    marks["进入（打招呼原动作）"] = [[0.0, round(i_in * DT, 3)]]
    marks["收回（打招呼原动作）"] = [[round(t_x, 3), round(t_end, 3)]]
    report("sweep_hello", S, marks, ("2",))
    print(f"  进入到 {i_in * DT:.2f} s（右手肘 {e[i_in]:.1f}°），收回从原编排的 {i_out * DT:.2f} s（{e[i_out]:.1f}°）开始；"
          f"扫描时肩滚转 {J['a2_shoulder_roll'][i_in]:.1f}°、肩俯仰真实 {J['a2_shoulder_pitch'][i_in]:.1f}°、大臂 {J['a2_upper_arm'][i_in]:.1f}°、小臂 {J['a2_forearm'][i_in]:.1f}°")
    info = (f"elbow_sweep.py hello：只动右手。进入和收回照搬打招呼编排（flow_hello）里右手的原动作；中间肩部停在打招呼的姿势，"
            f"右手肘在 {lo:g}～{hi:g}° 之间匀速来回：" + "、".join(f"{v:g}°/s × {k} 趟" for v, k in plan)
            + f"；加减速各 {a.ramp:g} s，两端各停 {a.dwell:g} s。左手停在回零位置。")
    write("sweep_hello", "右手肘匀速扫描（打招呼姿势）", info, S, marks, ["a2_elbow"])


def cross(a):
    """右手肘往下经过 79° 的姿势对照：肩部固定在几个姿势，肘用同样的参考（同样的起点、加减速、匀速）从上面放到 --bottom，
    看停在哪、停多久、脱开后多快跟不跟姿势走；每个姿势再换一个起点高度，看停的位置跟不跟起点走。只动右手。"""
    poses = [tuple(float(x) for x in p.split("/")) for p in a.poses.split(";")]
    tops = [float(x) for x in a.tops.split(",")]
    lo, nd = a.bottom, int(round(a.dwell / DT))
    if any(len(p) != 4 for p in poses):
        raise SystemExit('--poses 写成 "肩滚转/肩俯仰(真实)/大臂/小臂;…"')
    phys, read, _, h2 = sm.a2_pitch_tables()
    home = {}
    for arm in ("2", "4"):
        for j in proto.load_joints(CFG / f"arm{arm}" / "joints.csv"):
            home[f"a{arm}_{j.name}"] = at.home_deg(j)
    home["a2_shoulder_pitch"] = sm.interp(h2, read, phys)
    as_pose = lambda p, e: {"shoulder_roll": p[0], "shoulder_pitch": p[1], "upper_arm": p[2], "forearm": p[3], "elbow": e}   # noqa: E731
    pre = {"shoulder_roll": 0.0, "shoulder_pitch": 14.0, "elbow": 25.0, "upper_arm": 0.0, "forearm": 0.0}
    blend = lambda p0, p1, n: [p0 + (p1 - p0) * (1 - math.cos(math.pi * k / n)) / 2 for k in range(1, n + 1)]   # noqa: E731
    # 进入：同 chest，到第一个姿势、肘在第一个起点
    p0 = as_pose(poses[0], tops[0])
    ent = {"shoulder_roll": 30.0, "shoulder_pitch": poses[0][1], "elbow": 25.0, "upper_arm": 0.0, "forearm": 0.0}
    S = {}
    n_in = int(round((T_S + a.dwell) / DT))
    for real in REALS:
        ts, vs = [0.0, T_PRE, T_IN], [home[f"a2_{real}"], pre[real], ent[real]]
        if real == "elbow":
            ts += [T_IN + 0.2, T_IN + 0.75]
            vs += [25 + 0.15 * (tops[0] - 25), 25 + 0.9 * (tops[0] - 25)]
        ts += [T_S, T_S + a.dwell]
        vs += [p0[real], p0[real]]
        S[real] = list(PchipInterpolator(ts, vs)(np.arange(n_in + 1) * DT))
    t, marks, cur = T_S + a.dwell, {}, tops[0]
    t_sw = t

    def add(elbow_pts, shoulder):          # 肘走 elbow_pts，肩部停在 shoulder（或各自的点列）
        nonlocal t
        S["elbow"] += elbow_pts
        for real in REALS:
            if real != "elbow":
                S[real] += shoulder[real] if isinstance(shoulder[real], list) else [shoulder[real]] * len(elbow_pts)
        t += len(elbow_pts) * DT

    for pi, pose in enumerate(poses):
        pp = as_pose(pose, lo)
        if pi > 0:                          # 肘停在下端，肩部换到下一个姿势
            n_mv = int(round(a.move / DT))
            prev = as_pose(poses[pi - 1], lo)
            add([lo] * n_mv, {r: blend(prev[r], pp[r], n_mv) for r in REALS if r != "elbow"})
            add([lo] * nd, pp)
        for top in tops:
            for _ in range(a.passes):
                if cur == lo:
                    seg, _, T = pass_profile(lo, top, a.up_speed, a.ramp)
                    marks.setdefault(f"姿势{pi + 1} 上行", []).append([round(t, 3), round(t + T, 3)])
                    add(seg, pp)
                    add([top] * nd, pp)
                seg, _, T = pass_profile(top, lo, a.down_speed, a.ramp)
                marks.setdefault(f"姿势{pi + 1} {top:g}→{lo:g}° 下行", []).append([round(t, 3), round(t + T, 3)])
                add(seg, pp)
                add([lo] * nd, pp)
                cur = lo
    t_x = t
    # 退出：从下端直接放回（不再往下经过 79°）
    last = as_pose(poses[-1], lo)
    ent2 = {"shoulder_roll": 30.0, "shoulder_pitch": poses[-1][1], "elbow": 25.0, "upper_arm": 0.0, "forearm": 0.0}
    xs = [0.0, 0.3, 0.3 + 1.4, 0.3 + 2.0, 0.3 + 2.6]
    n_out = int(round(xs[-1] / DT))
    for real in REALS:
        ys = [last[real], last[real], ent2[real], pre[real], home[f"a2_{real}"]]
        S[real] += list(PchipInterpolator(xs, ys)(np.arange(1, n_out + 1) * DT))
    n = len(S["elbow"])
    out = {f"a2_{r}": S[r] for r in REALS}
    for r in REALS:
        out[f"a4_{r}"] = [home[f"a4_{r}"]] * n          # 左手停在回零位置
    marks["进出"] = [[0.0, T_S], [round(t_x + 0.3, 3), round((n - 1) * DT, 3)]]
    name = "sweep_cross79"
    print(f"{name}：{(n - 1) * DT:.1f} s；对照段 {t_sw:.2f}～{t_x:.2f} s")
    e = np.array(out["a2_elbow"])
    print(f"  右手肘最快 {np.abs(np.diff(e)).max() / DT:.0f}°/s（对照段里 {np.abs(np.diff(e[int(t_sw / DT):int(t_x / DT)])).max() / DT:.0f}°/s）")
    for pi, pose in enumerate(poses):
        ks = [sr.elbow_load4(pose[0], pose[1], x, pose[2]) for x in np.arange(lo, max(tops) + 0.5, 1.0)]
        print(f"  姿势{pi + 1}（肩滚转 {pose[0]:g}°、肩俯仰真实 {pose[1]:g}°、大臂 {pose[2]:g}°、小臂 {pose[3]:g}°）：肘 {lo:g}～{max(tops):g}° 的负载系数 {min(ks):.2f}～{max(ks):.2f}"
              f"（下端 {ks[0]:.2f}，79° {sr.elbow_load4(pose[0], pose[1], 79.0, pose[2]):.2f}）")
    print("  各分段：" + "、".join(f"{m} × {len(sp)}" for m, sp in marks.items()))
    info = ("elbow_sweep.py cross：只动右手。肩部依次固定在 " + "；".join(f"姿势{i + 1}（肩滚转 {p[0]:g}°、肩俯仰真实 {p[1]:g}°、大臂 {p[2]:g}°、小臂 {p[3]:g}°）" for i, p in enumerate(poses))
            + f"，右手肘从 {'、'.join(f'{x:g}°' for x in tops)} 各 {a.passes} 次以 {a.down_speed:g}°/s 放到 {lo:g}°（往上 {a.up_speed:g}°/s），"
            + f"加减速各 {a.ramp:g} s，两端各停 {a.dwell:g} s。最后从 {lo:g}° 直接放回。左手停在回零位置。")
    write(name, "右手肘往下过 79° 的姿势对照", info, out, marks, ["a2_elbow"])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("which", choices=["chest", "hello", "cross"])
    ap.add_argument("--poses", default="40/20/0/0;43/28/-18/26", help='cross：肩部姿势 "肩滚转/肩俯仰(真实)/大臂/小臂;…"（默认：A 的退出姿势；chest_big_2 里往下过 79° 顺的姿势）')
    ap.add_argument("--tops", default="88,94", help="cross：肘往下的起点 °（每个起点各 --passes 次）")
    ap.add_argument("--bottom", type=float, default=72.0, help="cross：肘放到多少度（参考只比 79° 低 7°，卡住时落后有上限）")
    ap.add_argument("--down-speed", type=float, default=30.0, help="cross：往下的匀速 °/s")
    ap.add_argument("--up-speed", type=float, default=20.0, help="cross：往上的匀速 °/s（下端负载系数到 0.89，从停住往上起步慢一点，落后攒得少）")
    ap.add_argument("--passes", type=int, default=3, help="cross：每个姿势、每个起点往下几次")
    ap.add_argument("--move", type=float, default=1.5, help="cross：换姿势用多少秒（肘停在下端）")
    ap.add_argument("--roll", type=float, default=40.0, help="chest：扫描时的肩滚转 °")
    ap.add_argument("--lo", type=float, default=86.0, help="肘下端 °（hello 默认 45）")
    ap.add_argument("--hi", type=float, default=106.0, help="肘上端 °（hello 默认 70）")
    ap.add_argument("--speeds", help='"速度x来回趟数,…"')
    ap.add_argument("--name", help="chest：输出文件名（不带 _traj.json）；默认按 --exit-peak 取 sweep_chest / sweep_chest_exit40")
    ap.add_argument("--ramp", type=float, default=0.12, help="每趟加速、减速各用多少秒（余弦）")
    ap.add_argument("--dwell", type=float, default=0.5, help="两端各停多少秒")
    ap.add_argument("--exit-peak", type=float, default=40.0,
                    help="chest：退出时肘从下端放回 25° 那一段的最快速度 °/s（各关节同步放慢）；0 = 原来的 1.0 s（约 91°/s），文件名 sweep_chest")
    a = ap.parse_args()
    {"chest": chest, "hello": hello, "cross": cross}[a.which](a)


if __name__ == "__main__":
    main()
